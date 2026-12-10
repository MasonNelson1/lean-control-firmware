#include "sd_store.h"

#include <Arduino.h>
#include <SdFat.h>
#include <TeensyThreads.h>
#include <atomic>
#include <cstdarg>
#include <cstdio>

#include "alldata.h"
#include "sd_logger.h"
#include "telemetry/Telemetry.h"

// The Teensy core's startup.c: PSRAM chips found at power-on, MB (0 = none).
extern "C" uint8_t external_psram_size;

// See sd_store.h for the calls the control loop makes, sd_logger.h for what
// the card thread does, sd_log.h for the format.
//
// ---------------------------------------------------------------- why a thread
// A card call cannot be bounded from outside the SdFat driver (SdFat 2.1.2 as
// shipped with the Teensy core, SdCard/SdioTeensy.cpp, FIFO_SDIO mode): every
// wait in it is its own BUSY_TIMEOUT_MICROS = 1 s (:36, waitTimeout :615,
// yieldTimeout :593), one writeSector() can go through several (:1030:
// waitTransferComplete, syncDevice = CMD12 + DAT0 busy, writeStart's CMD13 poll,
// CMD25), and writeData() (:1004) loops on the FIFO flag with no timeout at all
// (:1019). A card doing housekeeping, a worn card or one pulled out mid-write
// can therefore hold a call for seconds, or for good. Made from loop(), that
// stops the 5 ms control tick: past 250 ms the VESCs brake both wheels at 5 A
// on their own timeout and the rider's lean and the DISARM button go unread.
//
// So the control loop never makes a card call. Every one is made from a second
// thread (TeensyThreads, shipped with the Teensy core), and the TeensyThreads
// scheduler takes the processor back from it on a hardware timer, whatever it
// is doing:
//   - GPT1 interrupts every TickUs = 100 µs, at priority 255 (the lowest, so
//     it never delays another interrupt; TeensyThreads.cpp gtp1_init).
//   - The control loop (thread 0) runs MainTicks = 10 ticks (1 ms), then the
//     card thread gets ONE tick (setDefaultTimeSlice(1): it is switched out at
//     the next timer interrupt, <= 100 µs), or less if it has nothing to do
//     (threads.yield()). The switch saves r4-r11, s0-s31, FPSCR.
//   - The SDIO driver never turns interrupts off for long (one noInterrupts()
//     around two register writes, SdioTeensy.cpp :848), so the timer cannot be
//     held off.
// WORST CASE for the control loop, whatever the card does: it is paused for at
// most one tick (100 µs, plus the two context switches, about 1 µs) once per
// millisecond, i.e. about 9% of the processor while the card thread is busy,
// nothing while it is idle. A 5 ms control tick can start up to about 0.1 ms
// late. Enforced by the GPT1 interrupt and the time slices set in begin(),
// not by anything in SdFat. And the RAM buffer copies (LockedRing, below):
// interrupts off for one record (<= 257 bytes) or one sector (496 bytes),
// a microsecond or two.
//
// What moves to the thread: every SdFat call (mount, files, sectors, commits,
// the USB transfers' reads). What stays in loop(): everything else, unchanged.
// What they share, and how:
//   - the RAM ring: loop() pushes, the thread takes sectors out; each with
//     interrupts off (no switch can happen in between);
//   - `quiet` (loop -> thread) and the counters for DBG SD (thread -> loop, a
//     copy taken with interrupts off): plain values;
//   - the USB commands: loop() reads the port and writes every reply; the
//     thread only fills a one-reply mailbox (Mailbox below). The thread never
//     touches Serial, Serial1, telemetry, CAN, the ADC or any drive state.
// A thread that never comes back from a card call (writeData's loop on a dead
// card) is restarted by loop() after HangMs (watchdog in service()), at most
// MaxRestarts times; until then it costs the loop its one tick a millisecond.
//
// NOT MEASURED ON THE CHAIR YET (written without the hardware): everything
// above as it runs on the Teensy. building-with-charles.md has the check to
// run with the wheels off the ground before anyone rides.

namespace sdstore
{
namespace
{
constexpr int TickUs = 100;
constexpr int MainTicks = 10;
constexpr uint32_t HangMs = 60000; // a card call this long has hung (the longest real one, a mount with deletions, is seconds)
constexpr uint32_t MaxRestarts = 5;

// Interrupts off (and so no thread switch) for a few instructions; nests.
class IrqLock
{
public:
    IrqLock()
    {
        __asm__ volatile("mrs %0, primask" : "=r"(primask_)::"memory");
        __disable_irq();
    }
    ~IrqLock()
    {
        if (!(primask_ & 1))
            __enable_irq();
    }

private:
    uint32_t primask_;
};

// RAM2 has 511 kB free in this build and the firmware does not use malloc.
// 448 kB leaves 63 kB of it: about two minutes of logging, which is how long
// the card may stall before the oldest records go.
constexpr size_t RingBytes = 448 * 1024;
DMAMEM uint8_t ringStorage[RingBytes];
sdlog::Ring ring(ringStorage, RingBytes);

// The Bluetooth ride log's sector store (bt_log.h), turned on by the card
// thread the first time no card has been opened and none answers
// (btlog::Activation). With no PSRAM: ram1Sectors at once, then the record
// ring keeps its first RecordsWithoutCard bytes (eight seconds of logging: the
// card thread drains it every millisecond; a mount attempt holds that thread
// for far less) and the rest of it joins: 96 + 416 kB = 1024 sectors, about
// two minutes. RAM1 had 208 kB free for the stack before this; about 105 kB stay free.
// The all-data log (alldata.h, Full) writes about 23.5 kB/s riding: 32 kB would
// be 1.4 s of slack for the card thread, so it keeps 64 kB (2.8 s) and the store
// is 64 sectors smaller (960, 476 kB).
constexpr size_t RecordsWithoutCard = alldata::PROFILE == alldata::Profile::Full ? 64 * 1024 : 32 * 1024;
alignas(4) uint8_t ram1Sectors[96 * 1024];
btlog::SectorStore store;  // card thread pushes, loop() copies: each under IrqLock
btlog::Activation activation; // card thread, under IrqLock
volatile btlog::StoreKind storeKind = btlog::StoreKind::Off; // copy for loop()
uint8_t psramMb = 0;
btlog::RamSink sink;       // card thread only
alignas(4) uint8_t sinkSector[sdlog::SectorSize];
std::atomic<bool> sinkRan{false}; // thread -> loop: the store has taken a sector (for the one DBG EVT)

// The card thread's side of the ring.
class LockedRing final : public sdlog::Source
{
public:
    size_t pending() const override
    {
        IrqLock lock;
        return ring.pending();
    }
    size_t fill(uint8_t *payload, size_t capacity) override
    {
        IrqLock lock;
        return ring.fill(payload, capacity);
    }
};
LockedRing source;

SdFs sd;
bool mountedAtBoot = false;
const char CounterFile[] = "LEANSEQ.TXT";

void fileName(char out[24], uint32_t number) { snprintf(out, 24, "LEAN%04lu.BIN", static_cast<unsigned long>(number)); }

// ---------------------------------------------------------------- the card, over SdFat (card thread only)
class SdCardIo final : public sdlog::Card
{
public:
    bool mount() override
    {
        card_ = nullptr;
        // The first mount is done by begin() on the main thread, before the
        // scheduler starts (2026-12-08: on the chair sd.begin() never succeeded
        // from inside the card thread; it does from setup(), as in the build before).
        if (mountedAtBoot)
        {
            mountedAtBoot = false;
            card_ = static_cast<SdioCard *>(sd.card());
            error_ = 0;
            return true;
        }
        if (!sd.begin(SdioConfig(FIFO_SDIO)))
        {
            // An error code = the card did not answer (none in the slot, most
            // likely). No error code = it answered but holds no FAT/exFAT volume.
            error_ = sd.card() ? sd.card()->errorCode() : 0xFF;
            return false;
        }
        card_ = static_cast<SdioCard *>(sd.card());
        error_ = 0;
        return true;
    }
    uint8_t error() override { return card_ ? card_->errorCode() : error_; }
    uint32_t nowUs() override { return micros(); }
    bool busy() override { return card_ && card_->isBusy(); }
    bool write(uint32_t sector, const uint8_t *data) override { return card_ && card_->writeSector(sector, data); }
    bool commit() override { return card_ && card_->syncDevice(); }

    uint32_t counter() override
    {
        FsFile f;
        if (!f.open(CounterFile, O_RDONLY))
            return 0;
        char text[12] = {};
        const int n = f.read(text, sizeof(text) - 1);
        f.close();
        uint32_t value = 0;
        for (int i = 0; i < n && text[i] >= '0' && text[i] <= '9'; ++i)
            value = value * 10 + static_cast<uint32_t>(text[i] - '0');
        return value;
    }
    void setCounter(uint32_t value) override
    {
        // Fixed width, written over the old text: after the first time the
        // file never changes size, so this is a data sector, not the
        // allocation table. (The directory scan in Logger still keeps numbers
        // from repeating if this fails.)
        FsFile f;
        if (!f.open(CounterFile, O_WRONLY | O_CREAT))
            return;
        char text[12];
        const int n = snprintf(text, sizeof(text), "%010lu\n", static_cast<unsigned long>(value));
        f.write(text, static_cast<size_t>(n));
        f.close();
    }
    uint32_t highest() override { return scan(0, 0, true); }
    uint32_t oldest(uint32_t keepA, uint32_t keepB) override { return scan(keepA, keepB, false); }
    bool remove(uint32_t number) override
    {
        char name[24];
        fileName(name, number);
        return sd.remove(name);
    }
    Created create(uint32_t number, uint32_t bytes, uint32_t &first, uint32_t &sectors) override
    {
        char name[24];
        fileName(name, number);
        FsFile f;
        if (!f.open(name, O_RDWR | O_CREAT | O_EXCL))
            return Created::Failed;
        // In one piece, so a sector's place on the card is first + index.
        if (!f.preAllocate(bytes))
        {
            const bool cardFailed = card_ && card_->errorCode();
            f.remove();
            return cardFailed ? Created::Failed : Created::NoRoom;
        }
        uint32_t last = 0;
        if (!f.contiguousRange(&first, &last))
        {
            f.remove();
            return Created::Failed;
        }
        f.close();
        sectors = min(bytes / static_cast<uint32_t>(sdlog::SectorSize), last - first + 1);
        return Created::Ok;
    }
    uint32_t fileSectors(uint32_t number) override
    {
        char name[24];
        fileName(name, number);
        FsFile f;
        if (!f.open(name, O_RDONLY))
            return 0;
        return static_cast<uint32_t>(f.fileSize() / sdlog::SectorSize);
    }
    bool read(uint32_t number, uint32_t index, uint8_t *out) override
    {
        char name[24];
        fileName(name, number);
        FsFile f;
        return f.open(name, O_RDONLY) && f.seekSet(static_cast<uint64_t>(index) * sdlog::SectorSize) &&
               f.read(out, sdlog::SectorSize) == static_cast<int>(sdlog::SectorSize);
    }
    bool truncate(uint32_t number, uint32_t sectors) override
    {
        char name[24];
        fileName(name, number);
        FsFile f;
        return f.open(name, O_RDWR) && f.truncate(static_cast<uint64_t>(sectors) * sdlog::SectorSize) && f.close();
    }

private:
    // The highest log file number, or the lowest one other than keepA/keepB; 0 = none.
    uint32_t scan(uint32_t keepA, uint32_t keepB, bool wantHighest)
    {
        FsFile root, f;
        uint32_t found = 0;
        if (!root.open("/"))
            return 0;
        while (f.openNext(&root, O_RDONLY))
        {
            char name[32];
            f.getName(name, sizeof(name));
            if (!f.isDir() && sdlog::validName(name))
            {
                const uint32_t n = sdlog::fileNumberOf(name);
                if (wantHighest)
                    found = max(found, n);
                else if (n != keepA && n != keepB && (found == 0 || n < found))
                    found = n;
            }
            f.close();
        }
        root.close();
        return found;
    }

    SdioCard *card_ = nullptr;
    uint8_t error_ = 0;
};
SdCardIo cardIo;
sdlog::Logger logger(cardIo, source);

// ---------------------------------------------------------------- shared between loop() and the card thread
bool off = false;     // SD_LOG_ENABLED is false (records are collected from the first line until begin() says so)
bool started = false; // begin() has run
uint32_t stamp = 0;
int threadId = -1;
uint32_t restarts = 0;
std::atomic<bool> quiet{false};               // loop -> thread
std::atomic<bool> inStep{false};              // thread -> loop: in a card call since stepStartMs
std::atomic<uint32_t> stepStartMs{0};
sdlog::Logger::Stats published;               // thread -> loop, under IrqLock
alignas(8) uint8_t threadStack[16 * 1024];    // RAM1 (270 kB free in this build)

sdlog::Logger::Stats snapshot()
{
    IrqLock lock;
    return published;
}

// The USB commands. loop() reads them and writes every reply; the card thread
// does the card work and leaves one reply at a time here. Each command gets an
// id; a reply is sent only if it belongs to the command loop() is still
// waiting on, so nothing from an abandoned transfer reaches the port.
struct Mailbox
{
    std::atomic<uint32_t> requestId{0}; // loop -> thread: a command is waiting
    sdlog::Command command;             // written before requestId
    std::atomic<uint32_t> abortId{0};   // loop -> thread: give up this job
    std::atomic<uint32_t> jobId{0};     // thread -> loop: the job open now (0 none)
    std::atomic<bool> full{false};      // thread -> loop: the reply below is ready
    uint32_t id = 0;
    char text[112] = {};
    size_t textLength = 0;
    uint8_t data[2048] __attribute__((aligned(4)));
    size_t dataLength = 0; // raw bytes after the text, then a newline
    bool last = false;     // the job's final reply
};
Mailbox mail;

// ---------------------------------------------------------------- the card thread's side of the USB commands
// The size the laptop should fetch: for the file being written, what has been
// written (its size on the card is the whole pre-allocation).
uint32_t usedBytes(uint32_t number, uint64_t sizeOnCard)
{
    if (number == logger.currentFile())
        return logger.bytesInFile();
    return static_cast<uint32_t>(sizeOnCard / sdlog::SectorSize) * sdlog::SectorSize;
}

enum class Job : uint8_t
{
    None,
    List,
    Get,
};
Job job = Job::None;
uint32_t jobId = 0;
FsFile jobDir, jobFile;
char jobName[16] = {};
uint32_t jobCount = 0, getSize = 0, getOffset = 0, getCrc = 0;

void post(bool last, const char *format, ...) __attribute__((format(printf, 2, 3)));
void post(bool last, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(mail.text, sizeof(mail.text), format, args);
    va_end(args);
    mail.textLength = n > 0 && static_cast<size_t>(n) < sizeof(mail.text) ? static_cast<size_t>(n) : 0;
    mail.dataLength = 0;
    mail.last = last;
    mail.id = jobId;
    mail.full.store(true);
}

void closeJob()
{
    jobFile.close();
    jobDir.close();
    job = Job::None;
    jobId = 0;
    mail.jobId.store(0);
}

void startJob(const sdlog::Command &c)
{
    using Kind = sdlog::Command::Kind;
    const char *verb = c.kind == Kind::List ? "LS" : c.kind == Kind::Get ? "GET" : "RM";
    if (!logger.writing())
    {
        post(true, "SD ERR %s why=%s\n", verb, sdlog::stateName(logger.stats().state));
        closeJob();
        return;
    }
    if (c.kind == Kind::List)
    {
        if (!jobDir.open("/"))
        {
            post(true, "SD ERR LS why=fs\n");
            closeJob();
            return;
        }
        jobCount = 0;
        job = Job::List;
        return;
    }
    const uint32_t number = sdlog::fileNumberOf(c.name);
    if (c.kind == Kind::Remove)
    {
        if (number == logger.currentFile())
            post(true, "SD ERR RM why=current-file\n"); // it is cut to length and can go after the next power-on
        else if (sd.remove(c.name))
            post(true, "SD RM OK %s\n", c.name);
        else
            post(true, "SD ERR RM why=fs\n");
        closeJob();
        return;
    }
    if (!jobFile.open(c.name, O_RDONLY))
    {
        post(true, "SD ERR GET why=no-such-file\n");
        closeJob();
        return;
    }
    getSize = usedBytes(number, jobFile.fileSize());
    if (c.offset > getSize || !jobFile.seekSet(c.offset))
    {
        post(true, "SD ERR GET why=offset\n");
        closeJob();
        return;
    }
    memcpy(jobName, c.name, sizeof(jobName)); // both 16 bytes, c.name is terminated
    getOffset = c.offset;
    getCrc = 0;
    job = Job::Get;
    post(false, "SD GET OK %s %lu %lu\n", jobName, static_cast<unsigned long>(getSize),
         static_cast<unsigned long>(getOffset));
}

// One reply's worth of the job in progress: one directory entry, or one chunk of a file.
//     SD FILE <name> <bytes> <1 = the file being written now>
//     SD LS OK n=<files>
//     SD DATA <offset> <length> <crc32 of these bytes, hex>\n<length raw bytes>\n
//     SD END <name> <bytes> <crc32 of every byte sent by this GET, hex>
void continueJob()
{
    if (job == Job::List)
    {
        FsFile f;
        while (f.openNext(&jobDir, O_RDONLY))
        {
            char name[32];
            f.getName(name, sizeof(name));
            if (!f.isDir() && sdlog::validName(name))
            {
                const uint32_t number = sdlog::fileNumberOf(name);
                post(false, "SD FILE %s %lu %d\n", name, static_cast<unsigned long>(usedBytes(number, f.fileSize())),
                     number == logger.currentFile() ? 1 : 0);
                ++jobCount;
                return;
            }
            f.close();
        }
        post(true, "SD LS OK n=%lu\n", static_cast<unsigned long>(jobCount));
        closeJob();
        return;
    }
    if (getOffset < getSize)
    {
        const uint32_t n = min(static_cast<uint32_t>(sizeof(mail.data)), getSize - getOffset);
        if (jobFile.read(mail.data, n) != static_cast<int>(n))
        {
            post(true, "SD ERR GET why=read\n");
            closeJob();
            return;
        }
        const uint32_t crc = sdlog::crc32(mail.data, n);
        getCrc = sdlog::crc32(mail.data, n, getCrc);
        const uint32_t at = getOffset;
        getOffset += n;
        // The data is already in place in the mailbox.
        const int t = snprintf(mail.text, sizeof(mail.text), "SD DATA %lu %lu %08lx\n", static_cast<unsigned long>(at),
                               static_cast<unsigned long>(n), static_cast<unsigned long>(crc));
        mail.textLength = t > 0 && static_cast<size_t>(t) < sizeof(mail.text) ? static_cast<size_t>(t) : 0;
        mail.dataLength = n;
        mail.last = false;
        mail.id = jobId;
        mail.full.store(true);
        return;
    }
    post(true, "SD END %s %lu %08lx\n", jobName, static_cast<unsigned long>(getSize), static_cast<unsigned long>(getCrc));
    closeJob();
}

// Returns whether the card was used.
bool jobStep()
{
    if (jobId && mail.abortId.load() == jobId)
    {
        closeJob();
        return true;
    }
    if (mail.full.load())
        return false; // loop() has not sent (or dropped) the last reply yet
    const uint32_t request = mail.requestId.load();
    if (!jobId && request)
    {
        const sdlog::Command c = mail.command;
        jobId = request;
        mail.jobId.store(request);
        mail.requestId.store(0);
        if (mail.abortId.load() == jobId)
        {
            closeJob();
            return false;
        }
        startJob(c);
        return true;
    }
    if (jobId && job != Job::None)
    {
        continueJob();
        return true;
    }
    return false;
}

// With no card, the records go into the Bluetooth ride log's store instead
// (bt_log.h). No card call. Returns whether a sector was stored.
bool ramStep(uint32_t nowMs)
{
    const sdlog::Logger::Stats s = logger.stats();
    const bool wanted = btlog::sinkWanted(s.state, s.opens);
    if (!activation.settled())
    {
        IrqLock lock;
        activation.step(wanted, ring, store);
        storeKind = activation.kind();
    }
    if (!store.capacity() || !wanted || !sink.build(nowMs, source, store.next(), sinkSector))
        return false;
    {
        IrqLock lock;
        store.push(sinkSector);
    }
    sinkRan.store(true);
    return true;
}

void cardThread(void *)
{
    // A restarted thread: whatever the last one had open is dropped (closing a
    // read-only file is bookkeeping, no card call). The logger mounts again.
    jobFile.close();
    jobDir.close();
    job = Job::None;
    jobId = 0;
    for (;;)
    {
        const uint32_t now = millis();
        stepStartMs.store(now);
        inStep.store(true);
        bool used = jobStep();
        used = logger.step(now, quiet.load()) || used;
        inStep.store(false);
        used = ramStep(now) || used;
        {
            const sdlog::Logger::Stats s = logger.stats();
            IrqLock lock;
            published = s;
        }
        if (!used)
            threads.yield();
    }
}

void startThread()
{
    threadId = threads.addThread(cardThread, nullptr, sizeof(threadStack), threadStack);
}

// ---------------------------------------------------------------- loop()'s side of the USB commands
sdlog::CommandParser parser;
uint32_t activeId = 0, nextId = 0;
const char *activeVerb = "?";
uint32_t waitingSince = 0;

// Room for a reply and the telemetry lines of the same pass, so a transfer
// never makes the ordinary USB output wait.
constexpr int UsbRoomNeeded = sizeof(Mailbox::data) + 64 + 1024;
// The laptop stopped reading: give up rather than hold the file open.
constexpr uint32_t HostStallMs = 3000;

// One reply line on the USB port only. Replies start with "SD ".
void reply(const char *format, ...) __attribute__((format(printf, 1, 2)));
void reply(const char *format, ...)
{
    char line[96];
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line))
        Serial.write(reinterpret_cast<const uint8_t *>(line), static_cast<size_t>(n));
}

void abandon(const char *why)
{
    if (!activeId)
        return;
    if (why)
        reply("SD ERR %s why=%s\n", activeVerb, why);
    mail.abortId.store(activeId);
    activeId = 0;
}

void startCommand(const sdlog::Command &c, uint32_t nowMs, const sdlog::Motion &motion)
{
    using Kind = sdlog::Command::Kind;
    const char *verb = c.kind == Kind::List ? "LS" : c.kind == Kind::Get ? "GET" : c.kind == Kind::Remove ? "RM" : "?";
    if (c.kind == Kind::Stop)
    {
        abandon(nullptr);
        reply("SD STOP OK\n");
        return;
    }
    if (c.kind == Kind::Bad)
    {
        reply("SD ERR ? why=bad-command\n");
        return;
    }
    const sdlog::State state = snapshot().state;
    if (state != sdlog::State::Ready)
    {
        reply("SD ERR %s why=%s\n", verb, sdlog::stateName(state));
        return;
    }
    if (!sdlog::mayTransfer(motion))
    {
        reply("SD ERR %s why=not-disarmed-and-stopped\n", verb);
        return;
    }
    if (activeId || mail.requestId.load() || mail.jobId.load())
    {
        reply("SD ERR %s why=busy\n", verb);
        return;
    }
    mail.command = c;
    activeId = ++nextId;
    activeVerb = verb;
    waitingSince = nowMs;
    mail.requestId.store(activeId);
}

void pollCommands(uint32_t nowMs, const sdlog::Motion &motion)
{
    // A few bytes a pass: a command is under 40. Garbage is read and thrown away.
    for (int i = 0; i < 64 && Serial.available() > 0; ++i)
    {
        const sdlog::Command c = parser.feed(static_cast<char>(Serial.read()));
        if (c.kind != sdlog::Command::Kind::None)
        {
            startCommand(c, nowMs, motion);
            return;
        }
    }
}

void forwardReply(uint32_t nowMs, const sdlog::Motion &motion)
{
    if (activeId && !sdlog::mayTransfer(motion))
        abandon("aborted");
    if (!mail.full.load())
    {
        if (activeId && nowMs - waitingSince > HostStallMs + HangMs)
            abandon("card"); // the thread never answered (the watchdog restarts it)
        return;
    }
    if (mail.id != activeId)
    {
        mail.full.store(false); // from a transfer given up on
        return;
    }
    if (Serial.availableForWrite() < UsbRoomNeeded)
    {
        if (nowMs - waitingSince > HostStallMs)
            abandon("host-stalled");
        return;
    }
    Serial.write(reinterpret_cast<const uint8_t *>(mail.text), mail.textLength);
    if (mail.dataLength)
    {
        Serial.write(mail.data, mail.dataLength);
        Serial.write('\n');
    }
    if (mail.last)
        activeId = 0;
    waitingSince = nowMs;
    mail.full.store(false);
}

// ---------------------------------------------------------------- loop()'s side of the Bluetooth ride log
btlog::Dump dump;
bool quietNow = false; // the last service() pass's btlog::mayDump
char dumpLine[btlog::LineMax];
alignas(4) uint8_t dumpSector[sdlog::SectorSize];

// The store as the card thread last left it (it may turn on or grow any time).
void storeWindow(uint32_t &oldest, uint32_t &next, uint32_t &capacity)
{
    IrqLock lock;
    oldest = store.oldest();
    next = store.next();
    capacity = store.capacity();
}
void storeWindow(uint32_t &oldest, uint32_t &next)
{
    uint32_t capacity;
    storeWindow(oldest, next, capacity);
}

// At most two lines a pass, each only when Serial1 has room for all of it: the
// loop never waits, the UART sets the pace. The live telemetry stays off
// Bluetooth while a dump runs (telemetry::Telemetry::holdBluetooth).
void dumpService(uint32_t nowMs)
{
    for (int i = 0; i < 2 && dump.active(); ++i)
    {
        uint32_t oldest, next;
        storeWindow(oldest, next);
        const btlog::Dump::Action a = dump.poll(oldest, quietNow, nowMs);
        const int room = Serial1.availableForWrite();
        size_t n = 0;
        if (a.kind == btlog::Dump::Kind::Sector)
        {
            if (room < static_cast<int>(btlog::LineMax))
                break;
            bool held;
            {
                IrqLock lock;
                held = store.copy(a.seq, dumpSector);
            }
            if (!held)
                continue; // overwritten just now: the next poll says GONE
            n = btlog::sectorLine(a.seq, dumpSector, dumpLine);
            dump.sentSector(nowMs);
        }
        else
        {
            if (room < static_cast<int>(btlog::ShortLineMax))
                break;
            if (a.kind == btlog::Dump::Kind::Gone)
            {
                n = btlog::goneLine(a.seq, a.last, dumpLine);
                dump.skipGone(a.last, nowMs);
            }
            else
            {
                n = btlog::endLine(a.seq, a.last, a.why, dumpLine);
                dump.finish();
            }
        }
        Serial1.write(reinterpret_cast<const uint8_t *>(dumpLine), n);
    }
    telemetry::Telemetry::holdBluetooth(dump.active());
}

// ---------------------------------------------------------------- loop()'s DBG EVT lines and the watchdog
uint32_t seenOpens = 0, seenFailures = 0;
bool reportedSink = false;

void reportEvents(uint32_t nowMs, const sdlog::Logger::Stats &s)
{
    if (s.opens != seenOpens)
    {
        seenOpens = s.opens;
        // DBG EVT <ms> sd-open st=<state> file=<number> stamp=<BUILD_STAMP> took=<ms to mount and open> err=<card error code> del=<old logs deleted since boot>
        telemetry::Telemetry::logf("DBG EVT %lu sd-open st=%s file=%lu stamp=%08lx took=%lu err=%u del=%lu\n",
                                   static_cast<unsigned long>(nowMs), sdlog::stateName(s.state),
                                   static_cast<unsigned long>(s.file), static_cast<unsigned long>(stamp),
                                   static_cast<unsigned long>(s.openMs), s.cardError,
                                   static_cast<unsigned long>(s.deleted));
    }
    if (s.failures != seenFailures)
    {
        seenFailures = s.failures;
        // DBG EVT <ms> sd-error why=<state> err=<card error code> n=<failures since boot> wr=<sectors since boot>
        // Logging carries on into RAM and the card is mounted again (sd_logger.h).
        telemetry::Telemetry::logf("DBG EVT %lu sd-error why=%s err=%u n=%lu wr=%lu\n", static_cast<unsigned long>(nowMs),
                                   sdlog::stateName(s.lastFailure), s.cardError,
                                   static_cast<unsigned long>(s.failures),
                                   static_cast<unsigned long>(s.sectorsWritten));
    }
    if (!reportedSink && sinkRan.load())
    {
        reportedSink = true;
        // DBG EVT <ms> btlog-on store=<ram|psram> cap=<sectors>: no card, so the log
        // is kept in RAM for tools/bt_pull.py (bt_log.h).
        telemetry::Telemetry::logf("DBG EVT %lu btlog-on store=%s cap=%lu\n", static_cast<unsigned long>(nowMs),
                                   btlog::storeName(storeKind), static_cast<unsigned long>(store.capacity()));
    }
}

void watchdog(uint32_t nowMs)
{
    if (threadId < 0)
        return;
    // Hung in a card call, or ended by TeensyThreads (a stack overflow ends a thread quietly).
    const bool hung = inStep.load() && nowMs - stepStartMs.load() > HangMs;
    if (!hung && threads.getState(threadId) == Threads::RUNNING)
        return;
    const uint32_t stuckMs = nowMs - stepStartMs.load();
    // The thread is not running (this is loop()), so it is not in the middle
    // of a ring copy or a mailbox write: those happen with interrupts off or
    // end with a single store.
    threads.kill(threadId);
    threadId = -1;
    inStep.store(false);
    abandon("card");
    mail.requestId.store(0);
    mail.abortId.store(0);
    mail.jobId.store(0);
    mail.full.store(false);
    ++restarts;
    logger.restart(nowMs);
    {
        const sdlog::Logger::Stats s = logger.stats();
        IrqLock lock;
        published = s;
    }
    // DBG EVT <ms> sd-hung n=<restarts since boot> ms=<how long the card call had run>
    telemetry::Telemetry::logf("DBG EVT %lu sd-hung n=%lu ms=%lu\n", static_cast<unsigned long>(nowMs),
                               static_cast<unsigned long>(restarts), static_cast<unsigned long>(stuckMs));
    if (restarts <= MaxRestarts)
        startThread();
}
} // namespace

void begin(uint32_t buildStamp, bool on)
{
    stamp = buildStamp;
    off = !on;
    if (off)
    {
        IrqLock lock;
        published.state = sdlog::State::Disabled;
        ring = sdlog::Ring(ringStorage, RingBytes); // anything collected before this goes
        return;
    }
    started = true;
    mountedAtBoot = sd.begin(SdioConfig(FIFO_SDIO));
    // The Bluetooth ride log's store (bt_log.h): the PSRAM chip if fitted (all
    // of it but a margin), else RAM1 and most of the record ring. Only memory is
    // set aside here; the card thread turns the store on if no card is opened.
    uint8_t *psram = nullptr;
    size_t psramBytes = 0;
    psramMb = external_psram_size;
    if (external_psram_size > 0)
    {
        psramBytes = static_cast<size_t>(external_psram_size) * 1024 * 1024 - 64 * 1024;
        while (psramBytes >= 64 * 1024 && !(psram = static_cast<uint8_t *>(extmem_malloc(psramBytes))))
            psramBytes /= 2;
    }
    activation.configure(psram, psram ? psramBytes : 0, ram1Sectors, sizeof(ram1Sectors), ringStorage, RingBytes,
                         RecordsWithoutCard);
    // DBG EVT <ms> btlog psramMb=<chip size, 0 none> card=<answered at power-on>
    telemetry::Telemetry::logf("DBG EVT %lu btlog psramMb=%u card=%d\n", static_cast<unsigned long>(millis()),
                               external_psram_size, mountedAtBoot ? 1 : 0);
    logger.begin(buildStamp);
    // The scheduler (sd_store.cpp, top): a 100 µs tick; the control loop 10
    // ticks, every other thread (only this one) one tick at a time.
    threads.setMicroTimer(TickUs);
    threads.setDefaultTimeSlice(1);
    threads.setTimeSlice(0, MainTicks);
    startThread();
}

void add(const sdlog::Sample &sample)
{
    if (off)
        return;
    uint8_t record[2 + sdlog::SampleSize];
    const size_t size = sdlog::encodeSample(sample, record);
    IrqLock lock;
    ring.push(record, size);
}

void addRecord(const uint8_t *record, size_t size)
{
    if (off)
        return;
    IrqLock lock;
    ring.push(record, size);
}

static bool richText = false;
void setRichText(bool rich) { richText = rich; }

bool dumpActive() { return dump.active(); }

void addLine(const char *line, size_t length)
{
    if (off || !sdlog::keepLine(line, length, richText))
        return;
    uint8_t record[sdlog::RecordMax];
    const size_t size = sdlog::encodeText(millis(), line, length, record);
    IrqLock lock;
    ring.push(record, size);
}

void service(uint32_t nowMs, const sdlog::Motion &motion)
{
    if (!started)
        return;
    quiet.store(sdlog::quietMoment(motion));
    quietNow = btlog::mayDump(motion);
    pollCommands(nowMs, motion);
    forwardReply(nowMs, motion);
    dumpService(nowMs);
    static uint32_t lastCheck = 0;
    if (nowMs - lastCheck >= 10) // 100 times a second is plenty for events and the watchdog
    {
        lastCheck = nowMs;
        reportEvents(nowMs, snapshot());
        watchdog(nowMs);
    }
}

size_t statusLine(char *out, size_t size, uint32_t nowMs)
{
    const sdlog::Logger::Stats s = snapshot();
    size_t used, peak;
    uint32_t droppedRecords, droppedBytes;
    {
        IrqLock lock;
        used = ring.used();
        peak = ring.takePeak();
        droppedRecords = ring.droppedRecords();
        droppedBytes = ring.droppedBytes();
    }
    uint32_t oldest, next;
    uint32_t capacity;
    storeWindow(oldest, next, capacity);
    const long age = s.everWritten ? static_cast<long>(nowMs - s.lastWriteMs) : -1;
    const long sinceCommit = s.everCommitted ? static_cast<long>(nowMs - s.lastCommitMs) : -1;
    const int n = snprintf(out, size,
                           "DBG SD %lu st=%s file=%lu kb=%lu buf=%lu peak=%lu drop=%lu/%lu wr=%lu maxUs=%lu slow=%lu "
                           "cmtUs=%lu err=%u openMs=%lu age=%ld cmt=%ld totKb=%lu stall=%lu errs=%lu last=%s "
                           "mounts=%lu del=%lu rew=%lu hung=%lu bt=%s:%lu/%lu pmb=%u\n",
                           static_cast<unsigned long>(nowMs), sdlog::stateName(s.state),
                           static_cast<unsigned long>(s.file), static_cast<unsigned long>(s.bytesInFile / 1024),
                           static_cast<unsigned long>(used), static_cast<unsigned long>(peak),
                           static_cast<unsigned long>(droppedRecords), static_cast<unsigned long>(droppedBytes),
                           static_cast<unsigned long>(s.sectorsWritten), static_cast<unsigned long>(s.maxWriteUs),
                           static_cast<unsigned long>(s.slowWrites), static_cast<unsigned long>(s.maxCommitUs),
                           s.cardError, static_cast<unsigned long>(s.openMs), age, sinceCommit,
                           static_cast<unsigned long>(s.sectorsWritten / 2), static_cast<unsigned long>(s.stalls),
                           static_cast<unsigned long>(s.failures), sdlog::stateName(s.lastFailure),
                           static_cast<unsigned long>(s.mounts), static_cast<unsigned long>(s.deleted),
                           static_cast<unsigned long>(s.rewritten), static_cast<unsigned long>(restarts),
                           btlog::storeName(storeKind), static_cast<unsigned long>(next - 1),
                           static_cast<unsigned long>(capacity), psramMb);
    return n > 0 && static_cast<size_t>(n) < size ? static_cast<size_t>(n) : 0;
}

int btCommand(uint8_t command, const uint8_t *body, size_t size, uint8_t *out, size_t capacity)
{
    if (capacity < btlog::ReplyMax)
        return -1;
    uint32_t oldest, next, storeCap;
    storeWindow(oldest, next, storeCap);
    if (command == btlog::CmdInfo)
    {
        if (size)
            return -1;
        const sdlog::Logger::Stats s = snapshot();
        btlog::Info i;
        i.store = storeKind;
        i.recording = storeCap && btlog::sinkWanted(s.state, s.opens);
        i.dumping = dump.active();
        i.quiet = quietNow;
        i.stamp = stamp;
        i.nowMs = millis();
        i.oldest = oldest;
        i.next = next;
        i.capacity = storeCap;
        {
            IrqLock lock;
            i.droppedRecords = ring.droppedRecords();
        }
        return static_cast<int>(btlog::infoReply(i, out));
    }
    if (command == btlog::CmdDump)
    {
        uint32_t from = 0, count = 0;
        if (!btlog::parseDump(body, size, from, count))
            return -1;
        btlog::DumpResult r = btlog::DumpResult::Started;
        if (!storeCap)
            r = btlog::DumpResult::Off;
        else if (!quietNow)
            r = btlog::DumpResult::NotQuiet;
        else
            dump.start(from, count, oldest, next, millis());
        const bool ok = r == btlog::DumpResult::Started;
        return static_cast<int>(btlog::dumpReply(r, ok ? dump.from() : from, ok ? dump.end() : from,
                                                 oldest, next, out));
    }
    if (command == btlog::CmdFind)
    {
        if (size != 4)
            return -1;
        const uint32_t ms = sdlog::get32(body);
        uint32_t seq, seqMs = 0, oldestMs = 0, newestMs = 0;
        {
            IrqLock lock; // about ten peeks of a few bytes
            seq = btlog::findSector(store, ms);
            if (store.held())
            {
                btlog::firstMs(store.peek(seq), seqMs);
                btlog::firstMs(store.peek(store.oldest()), oldestMs);
                btlog::firstMs(store.peek(store.next() - 1), newestMs);
            }
        }
        return static_cast<int>(btlog::findReply(seq, seqMs, oldest, next, oldestMs, newestMs, out));
    }
    if (command == btlog::CmdStop)
    {
        if (size)
            return -1;
        out[0] = dump.active() ? 1 : 0;
        dump.stop();
        return 1;
    }
    return -1;
}
} // namespace sdstore
