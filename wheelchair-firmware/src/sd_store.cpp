#include "sd_store.h"

#include <Arduino.h>
#include <SdFat.h>
#include <cstdarg>
#include <cstdio>

#include "telemetry/Telemetry.h"

// See sd_store.h for when the card is touched, sd_log.h for everything else.
//
// What the write path costs, from the library source (SdFat 2.1.2 as shipped
// with the Teensy core, SdCard/SdioTeensy.cpp, FIFO_SDIO mode):
//   - SdioCard::isBusy() only reads controller registers.
//   - SdioCard::writeSector() to the sector after the last one written, on a
//     card that is not busy, copies 512 bytes into the controller's FIFO and
//     returns; the controller sends them on its own. The first sector after a
//     pause also sends two commands (CMD13, CMD25). The library's own
//     TeensySdioLogger example gives 11 µs for that first sector and 5 µs for
//     the rest on a Teensy 4.1.
//   - Every wait inside the driver gives up after BUSY_TIMEOUT_MICROS = 1 s
//     (SdioTeensy.cpp:36, waitTimeout :615, yieldTimeout :593), and it cannot
//     be lowered from here. One call can go through several of them:
//       writeSector() :1030  waitTransferComplete (1 s); if the stream is not
//                            open at this sector, syncDevice (CMD12: 2 waits,
//                            then DAT0 busy: 1 s) and writeStart :1097 (the
//                            CMD13 poll: 1 s, which a card that has been pulled
//                            out takes in full; then CMD25: 2 waits);
//       writeData() :1004    the FIFO wait (1 s), then eight loops on the
//                            FIFO flag with NO timeout (:1019).
//       syncDevice() :989    waitTransferComplete (1 s), CMD12 (2 waits), DAT0
//                            busy (1 s): the commit.
//     So the ceiling for one call is several seconds, and none at all if the
//     SD controller's FIFO flag never comes up. That is why the card is only
//     touched in DISARM with the wheels stopped (sdlog::mayTouchCard), and each
//     call is timed: a write over 100 ms (sdlog::StallUs) or a commit over
//     200 ms (sdlog::CommitStallUs) ends logging for this boot, and the slowest
//     so far are in DBG SD maxUs= and cmtUs=. Not timed: begin(), the next
//     file when one fills, and the calls a USB command makes.
// The file is pre-allocated and written by sector number, past the file system,
// so a write never reads or updates the card's allocation table.
//
// NOT MEASURED ON THE CHAIR YET (written without the hardware): the real write
// times, how long begin() takes, and the USB transfer rate.

namespace sdstore
{
namespace
{
// RAM2 has 511 kB free in this build and the firmware does not use malloc.
// 448 kB leaves 63 kB of it. At about 3.6 kB/s (50 samples of 64 bytes, and the
// text lines) that is about two minutes of driving without a standstill.
constexpr size_t RingBytes = 448 * 1024;
DMAMEM uint8_t ringStorage[RingBytes];
sdlog::Ring ring(ringStorage, RingBytes);
sdlog::Writer writer;

SdFs sd;
SdioCard *card = nullptr; // set once the volume is mounted
uint32_t firstSector = 0; // the card sector that holds the file's sector 0
uint32_t stamp = 0;
uint32_t bootNumber = 0;
uint16_t part = 0;
uint32_t openMs = 0;
uint8_t cardError = 0;
bool needSettle = false;      // the card was left mid-transfer; end that before writing
bool failureReported = false; // the DBG EVT sd-stop line went out
alignas(4) uint8_t block[2048];

constexpr uint32_t SmallestFileBytes = 4UL * 1024 * 1024;
const char CounterFile[] = "LEANSEQ.TXT";

void fileName(char out[24], uint32_t number) { snprintf(out, 24, "LEAN%04lu.BIN", static_cast<unsigned long>(number)); }

// ---------------------------------------------------------------- setup-time file work (blocking)
uint32_t readCounter()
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

void writeCounter(uint32_t value)
{
    FsFile f;
    if (!f.open(CounterFile, O_WRONLY | O_CREAT | O_TRUNC))
        return; // the directory scan in begin() still keeps numbers from repeating
    char text[12];
    const int n = snprintf(text, sizeof(text), "%lu\n", static_cast<unsigned long>(value));
    f.write(text, static_cast<size_t>(n));
    f.close();
}

// The highest LEANnnnn.BIN on the card, 0 if none.
uint32_t highestFile()
{
    FsFile root, f;
    uint32_t highest = 0;
    if (!root.open("/"))
        return 0;
    while (f.openNext(&root, O_RDONLY))
    {
        char name[32];
        f.getName(name, sizeof(name));
        if (!f.isDir() && sdlog::validName(name))
            highest = max(highest, sdlog::fileNumberOf(name));
        f.close();
    }
    root.close();
    return highest;
}

bool readFileSector(FsFile &f, uint32_t index)
{
    return f.seekSet(static_cast<uint64_t>(index) * sdlog::SectorSize) &&
           f.read(block, sdlog::SectorSize) == static_cast<int>(sdlog::SectorSize);
}

// The previous boot's file still has its pre-allocated size. Find its last
// written sector (the sectors are numbered and checked, and written in order,
// so a binary search finds the end in about 17 reads) and cut the file there.
void finishFile(uint32_t number)
{
    char name[24];
    fileName(name, number);
    FsFile f;
    if (!f.open(name, O_RDWR))
        return;
    const uint32_t sectors = static_cast<uint32_t>(f.fileSize() / sdlog::SectorSize);
    if (!(sectors >= 1 && readFileSector(f, 0) && sdlog::fileHeaderValid(block, number)))
    {
        // The power went between creating the file and writing its header: it
        // holds nothing. Emptied, not deleted, so its number is not used again.
        f.truncate(0);
    }
    else
    {
        uint32_t whole = 1, end = sectors; // sectors below `whole` are good; `end` is past the last candidate
        while (whole < end)
        {
            const uint32_t mid = whole + (end - whole) / 2;
            if (readFileSector(f, mid) && sdlog::dataSectorValid(block, number, mid))
                whole = mid + 1;
            else
                end = mid;
        }
        if (static_cast<uint64_t>(whole) * sdlog::SectorSize < f.fileSize())
            f.truncate(static_cast<uint64_t>(whole) * sdlog::SectorSize);
    }
    f.close();
}

// Creates, pre-allocates and heads the next file. Blocking: setup(), or DISARM
// with the wheels stopped when a file has filled.
bool openNextFile()
{
    const uint32_t number = max(readCounter(), highestFile()) + 1;
    writeCounter(number);
    if (bootNumber == 0)
        bootNumber = number;
    char name[24];
    fileName(name, number);
    FsFile f;
    if (!f.open(name, O_RDWR | O_CREAT | O_EXCL))
        return false;
    // Contiguous, so a sector's place on the card is first + index. Less than
    // 64 MB free in one piece: take what there is, down to 4 MB.
    uint32_t bytes = sdlog::FileBytes;
    while (bytes >= SmallestFileBytes && !f.preAllocate(bytes))
        bytes /= 2;
    uint32_t first = 0, last = 0;
    if (bytes < SmallestFileBytes || !f.contiguousRange(&first, &last))
    {
        f.remove();
        return false;
    }
    f.close();
    static uint8_t header[sdlog::SectorSize] __attribute__((aligned(4)));
    sdlog::buildFileHeader(header, stamp, number, bootNumber, part);
    if (!card->writeSector(first, header) || !card->syncDevice())
        return false;
    firstSector = first;
    writer.begin(number, min(bytes / static_cast<uint32_t>(sdlog::SectorSize), last - first + 1));
    return true;
}

// ---------------------------------------------------------------- the USB commands
enum class Job : uint8_t
{
    None,
    List,
    Get,
};
Job job = Job::None;
sdlog::CommandParser parser;
FsFile jobDir, jobFile;
char jobName[16] = {};
uint32_t jobCount = 0;
uint32_t getSize = 0, getOffset = 0, getCrc = 0;
uint32_t jobWaitingSince = 0;

// A data chunk, and room left over for the telemetry lines of the same pass,
// so a transfer never makes the ordinary USB output wait.
constexpr int ChunkBytes = sizeof(block);
constexpr int UsbRoomNeeded = ChunkBytes + 64 + 1024;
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

// The file system left the card in whatever state its last call needed. Back to
// idle, so the next log write starts cleanly.
void settle()
{
    needSettle = false;
    writer.streamClosed();
    if (card && !card->syncDevice() && writer.state() == sdlog::State::Ready)
        writer.fail(sdlog::State::WriteError);
}

void endJob(bool maySettleNow)
{
    jobFile.close();
    jobDir.close();
    job = Job::None;
    if (maySettleNow)
        settle();
    else
        needSettle = true;
}

// The size the laptop should fetch: for this boot's file, what has been written
// (its size on the card is the whole pre-allocation).
uint32_t usedBytes(uint32_t number, uint64_t sizeOnCard)
{
    if (number == writer.fileNumber())
        return writer.bytesInFile();
    return static_cast<uint32_t>(sizeOnCard / sdlog::SectorSize) * sdlog::SectorSize;
}

void startCommand(const sdlog::Command &c, uint32_t nowMs, const sdlog::Motion &motion)
{
    using Kind = sdlog::Command::Kind;
    const char *verb = c.kind == Kind::List ? "LS" : c.kind == Kind::Get ? "GET" : c.kind == Kind::Remove ? "RM" : "?";
    if (c.kind == Kind::Stop)
    {
        if (job != Job::None)
            endJob(sdlog::mayWrite(motion));
        reply("SD STOP OK\n");
        return;
    }
    if (c.kind == Kind::Bad)
    {
        reply("SD ERR ? why=bad-command\n");
        return;
    }
    if (!card)
    {
        reply("SD ERR %s why=%s\n", verb, sdlog::stateName(writer.state()));
        return;
    }
    if (!sdlog::mayTransfer(motion))
    {
        reply("SD ERR %s why=not-disarmed-and-stopped\n", verb);
        return;
    }
    if (job != Job::None)
    {
        reply("SD ERR %s why=busy\n", verb);
        return;
    }
    writer.streamClosed(); // the file system ends the write stream itself when it needs the card
    jobWaitingSince = nowMs;
    if (c.kind == Kind::List)
    {
        if (!jobDir.open("/"))
        {
            reply("SD ERR LS why=fs\n");
            settle();
            return;
        }
        jobCount = 0;
        job = Job::List;
        return;
    }
    const uint32_t number = sdlog::fileNumberOf(c.name);
    if (c.kind == Kind::Remove)
    {
        if (number == writer.fileNumber())
            reply("SD ERR RM why=current-file\n"); // it is cut to length and can go after the next power-on
        else if (sd.remove(c.name))
            reply("SD RM OK %s\n", c.name);
        else
            reply("SD ERR RM why=fs\n");
        settle();
        return;
    }
    if (!jobFile.open(c.name, O_RDONLY))
    {
        reply("SD ERR GET why=no-such-file\n");
        settle();
        return;
    }
    getSize = usedBytes(number, jobFile.fileSize());
    if (c.offset > getSize || !jobFile.seekSet(c.offset))
    {
        reply("SD ERR GET why=offset\n");
        endJob(true);
        return;
    }
    memcpy(jobName, c.name, sizeof(jobName)); // both 16 bytes, c.name is terminated
    getOffset = c.offset;
    getCrc = 0;
    job = Job::Get;
    reply("SD GET OK %s %lu %lu\n", jobName, static_cast<unsigned long>(getSize), static_cast<unsigned long>(getOffset));
}

// One slice of the job in progress: one directory entry, or one chunk of a file.
//     SD FILE <name> <bytes> <1 = this boot's file, still being written>
//     SD LS OK n=<files>
//     SD DATA <offset> <length> <crc32 of these bytes, hex>\n<length raw bytes>\n
//     SD END <name> <bytes> <crc32 of every byte sent by this GET, hex>
void runJob(uint32_t nowMs, const sdlog::Motion &motion)
{
    const char *verb = job == Job::List ? "LS" : "GET";
    if (!sdlog::mayTransfer(motion))
    {
        reply("SD ERR %s why=aborted\n", verb);
        endJob(sdlog::mayWrite(motion));
        return;
    }
    if (Serial.availableForWrite() < UsbRoomNeeded)
    {
        if (nowMs - jobWaitingSince > HostStallMs)
        {
            reply("SD ERR %s why=host-stalled\n", verb);
            endJob(true);
        }
        return;
    }
    jobWaitingSince = nowMs;
    if (job == Job::List)
    {
        FsFile f;
        if (!f.openNext(&jobDir, O_RDONLY))
        {
            reply("SD LS OK n=%lu\n", static_cast<unsigned long>(jobCount));
            endJob(true);
            return;
        }
        char name[32];
        f.getName(name, sizeof(name));
        if (!f.isDir() && sdlog::validName(name))
        {
            const uint32_t number = sdlog::fileNumberOf(name);
            reply("SD FILE %s %lu %d\n", name, static_cast<unsigned long>(usedBytes(number, f.fileSize())),
                  number == writer.fileNumber() ? 1 : 0);
            ++jobCount;
        }
        f.close();
        return;
    }
    if (getOffset < getSize)
    {
        const uint32_t n = min(static_cast<uint32_t>(ChunkBytes), getSize - getOffset);
        if (jobFile.read(block, n) != static_cast<int>(n))
        {
            reply("SD ERR GET why=read\n");
            endJob(true);
            return;
        }
        reply("SD DATA %lu %lu %08lx\n", static_cast<unsigned long>(getOffset), static_cast<unsigned long>(n),
              static_cast<unsigned long>(sdlog::crc32(block, n)));
        Serial.write(block, n);
        Serial.write('\n');
        getCrc = sdlog::crc32(block, n, getCrc);
        getOffset += n;
        return;
    }
    reply("SD END %s %lu %08lx\n", jobName, static_cast<unsigned long>(getSize), static_cast<unsigned long>(getCrc));
    endJob(true);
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

void reportFailure()
{
    const sdlog::State s = writer.state();
    if (failureReported || (s != sdlog::State::WriteError && s != sdlog::State::Stalled))
        return;
    failureReported = true;
    cardError = card ? card->errorCode() : cardError;
    // DBG EVT <ms> sd-stop why=<write-error|stalled> err=<card error code> maxUs=<slowest write> cmtUs=<slowest commit>
    telemetry::Telemetry::logf("DBG EVT %lu sd-stop why=%s err=%u maxUs=%lu cmtUs=%lu\n",
                               static_cast<unsigned long>(millis()), sdlog::stateName(s), cardError,
                               static_cast<unsigned long>(writer.maxWriteUs()),
                               static_cast<unsigned long>(writer.maxCommitUs()));
}
} // namespace

void begin(uint32_t buildStamp, bool enabled)
{
    stamp = buildStamp;
    if (!enabled)
    {
        writer.fail(sdlog::State::Disabled);
        return;
    }
    const uint32_t started = millis();
    if (!sd.begin(SdioConfig(FIFO_SDIO)))
    {
        // An error code = the card did not answer (none in the slot, most
        // likely). No error code = it answered but holds no FAT/exFAT volume.
        cardError = sd.card() ? sd.card()->errorCode() : 0xFF;
        writer.fail(cardError ? sdlog::State::NoCard : sdlog::State::BadFormat);
    }
    else
    {
        card = static_cast<SdioCard *>(sd.card());
        const uint32_t previous = highestFile();
        if (previous)
            finishFile(previous);
        if (!openNextFile())
        {
            cardError = card->errorCode();
            writer.fail(sdlog::State::NoSpace);
        }
    }
    openMs = millis() - started;
    // DBG EVT <ms> sd-open st=<state> file=<number, 0 none> stamp=<BUILD_STAMP> took=<ms in the card> err=<card error code>
    telemetry::Telemetry::logf("DBG EVT %lu sd-open st=%s file=%lu stamp=%08lx took=%lu err=%u\n",
                               static_cast<unsigned long>(millis()), sdlog::stateName(writer.state()),
                               static_cast<unsigned long>(writer.fileNumber()), static_cast<unsigned long>(stamp),
                               static_cast<unsigned long>(openMs), cardError);
}

void add(const sdlog::Sample &sample)
{
    if (!sdlog::collecting(writer.state()))
        return;
    uint8_t record[2 + sdlog::SampleSize];
    ring.push(record, sdlog::encodeSample(sample, record));
}

void addLine(const char *line, size_t length)
{
    if (!sdlog::collecting(writer.state()) || !sdlog::keepLine(line, length))
        return;
    uint8_t record[sdlog::RecordMax];
    ring.push(record, sdlog::encodeText(millis(), line, length, record));
}

void service(uint32_t nowMs, const sdlog::Motion &motion)
{
    pollCommands(nowMs, motion);
    if (job != Job::None)
    {
        runJob(nowMs, motion); // the log waits in RAM while a transfer runs
        return;
    }
    const bool mayTouch = sdlog::mayWrite(motion);
    if (!card || !mayTouch)
        return;
    if (needSettle)
    {
        settle();
        return;
    }
    // This file is full: the next one (it takes as long as it did in setup();
    // mayTouch already says DISARM with the wheels stopped).
    if (writer.state() == sdlog::State::Full)
    {
        ++part;
        if (!openNextFile())
            writer.fail(sdlog::State::NoSpace);
        telemetry::Telemetry::logf("DBG EVT %lu sd-open st=%s file=%lu stamp=%08lx took=0 err=%u\n",
                                   static_cast<unsigned long>(millis()), sdlog::stateName(writer.state()),
                                   static_cast<unsigned long>(writer.fileNumber()), static_cast<unsigned long>(stamp),
                                   card->errorCode());
        return;
    }
    if (writer.state() != sdlog::State::Ready)
        return;
    switch (writer.next(nowMs, mayTouch, /*mayCommit=*/mayTouch, card->isBusy(), ring))
    {
    case sdlog::Writer::Step::Write:
    {
        const uint32_t index = writer.index();
        const uint8_t *sector = writer.sector(ring);
        const uint32_t t = micros();
        const bool ok = card->writeSector(firstSector + index, sector);
        writer.wrote(ok, micros() - t, nowMs);
        break;
    }
    case sdlog::Writer::Step::Commit:
    {
        const uint32_t t = micros();
        const bool ok = card->syncDevice();
        writer.committed(ok, micros() - t, nowMs);
        break;
    }
    case sdlog::Writer::Step::None:
        break;
    }
    reportFailure();
}

size_t statusLine(char *out, size_t size, uint32_t nowMs)
{
    const int n = snprintf(out, size,
                           "DBG SD %lu st=%s file=%lu kb=%lu buf=%lu peak=%lu drop=%lu/%lu wr=%lu maxUs=%lu slow=%lu "
                           "cmtUs=%lu err=%u openMs=%lu\n",
                           static_cast<unsigned long>(nowMs), sdlog::stateName(writer.state()),
                           static_cast<unsigned long>(writer.fileNumber()),
                           static_cast<unsigned long>(writer.fileNumber() ? writer.bytesInFile() / 1024 : 0),
                           static_cast<unsigned long>(ring.used()), static_cast<unsigned long>(ring.takePeak()),
                           static_cast<unsigned long>(ring.droppedRecords()),
                           static_cast<unsigned long>(ring.droppedBytes()),
                           static_cast<unsigned long>(writer.sectorsWritten()),
                           static_cast<unsigned long>(writer.maxWriteUs()),
                           static_cast<unsigned long>(writer.slowWrites()),
                           static_cast<unsigned long>(writer.maxCommitUs()), cardError,
                           static_cast<unsigned long>(openMs));
    return n > 0 && static_cast<size_t>(n) < size ? static_cast<size_t>(n) : 0;
}
} // namespace sdstore
