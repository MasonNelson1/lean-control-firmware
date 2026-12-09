#pragma once

// The card thread's logic for the ride log (2026-12-08). LOG ONLY. sd_log.h has
// the format, the ring buffer and the writer; sd_store.cpp runs this in its own
// thread over SdFat. Pure: no Arduino, no SdFat. Tests:
// tests/native/sd_logger_test.cpp, against a simulated card.
//
// Every Card call may block for as long as the card likes (the SdFat driver's
// own 1 s waits, several in a row, one loop with no timeout at all). That is
// allowed here and nowhere else: these calls are made only from the card
// thread, which the control loop preempts (sd_store.cpp). So nothing in this
// file has to be quick; it has to be right, and never stop logging for good.
//
// One step() is at most one card operation:
//   mount       the card and its volume, from scratch (power-on, or after any failure)
//   finish      cut the highest log file to its written length (the one a power
//               cut, or a failure, left at its pre-allocated size)
//   open        a new file numbered above every other, pre-allocated in one piece;
//               no room: delete the oldest log files until it fits (rolling)
//   write       one sector at the next place in the file: no file-system work
//   commit      end the card's write stream so it puts what it holds into flash
// Any failure: mount again after RetryFirstMs, doubling to RetryMaxMs while it
// keeps failing. A sector whose write failed goes first into the next file.
//
// When the file system is written (directory, allocation table, LEANSEQ.TXT):
// mount -> finish -> open, i.e. at power-on, after a failure, when a file fills
// (64 MB, about 4.5 h of logging; swapped early, in the last eighth, at the
// first quiet moment), and an SD RM from the laptop. Never per sector.

#include "sd_log.h"

namespace sdlog
{
// The card and its file system, as the logger needs them. Log files are named
// by number (LEANnnnn.BIN in the root). Implemented over SdFat in sd_store.cpp
// and over a simulated card in the tests.
class Card
{
public:
    enum class Created : uint8_t
    {
        Ok,
        NoRoom, // not enough free space in one piece (nothing is left behind)
        Failed, // the card or the file system failed
    };
    // (Re)initialise the card and mount its volume. False: error() != 0 means
    // the card did not answer (none in the slot); 0 means no FAT/exFAT volume.
    virtual bool mount() = 0;
    virtual uint8_t error() = 0;
    virtual uint32_t nowUs() = 0; // for timing the calls only
    // Raw sectors by card address. busy() only reads controller registers.
    virtual bool busy() = 0;
    virtual bool write(uint32_t sector, const uint8_t *data) = 0;
    virtual bool commit() = 0;
    // Log files.
    virtual uint32_t counter() = 0; // LEANSEQ.TXT, 0 if none
    virtual void setCounter(uint32_t number) = 0;
    virtual uint32_t highest() = 0;                              // 0 = none
    virtual uint32_t oldest(uint32_t keepA, uint32_t keepB) = 0; // lowest number but those two; 0 = none
    virtual bool remove(uint32_t number) = 0;
    // Create `number`, reserve `bytes` for it in one piece: `first` = the card
    // sector of its sector 0, `sectors` = how many it has.
    virtual Created create(uint32_t number, uint32_t bytes, uint32_t &first, uint32_t &sectors) = 0;
    virtual uint32_t fileSectors(uint32_t number) = 0;
    virtual bool read(uint32_t number, uint32_t index, uint8_t *out) = 0; // false = the card failed
    virtual bool truncate(uint32_t number, uint32_t sectors) = 0;

protected:
    ~Card() = default;
};

// A file smaller than this is not worth opening.
constexpr uint32_t SmallestFileBytes = 4UL * 1024 * 1024;
// Mount again after a failure this much later, doubling up to RetryMaxMs; back
// to RetryFirstMs once the card has worked for HealthyMs.
constexpr uint32_t RetryFirstMs = 1000;
constexpr uint32_t RetryMaxMs = 60000;
constexpr uint32_t HealthyMs = 30000;

class Logger
{
public:
    // What DBG SD shows. Copied out by the card thread after every step.
    struct Stats
    {
        State state = State::Starting;
        State lastFailure = State::Ready; // Ready = none yet
        uint8_t cardError = 0;
        uint32_t file = 0, bytesInFile = 0;
        uint32_t sectorsWritten = 0; // data sectors since boot
        uint32_t lastWriteMs = 0, lastCommitMs = 0;
        bool everWritten = false, everCommitted = false;
        uint32_t maxWriteUs = 0, slowWrites = 0, stalls = 0, maxCommitUs = 0;
        uint32_t failures = 0, mounts = 0, opens = 0, deleted = 0;
        uint32_t rewritten = 0; // sectors written again into a new file after a failure
        uint32_t openMs = 0; // the last mount-and-open, or the last new file
    };

    Logger(Card &card, Source &source) : card_(card), source_(source) {}

    void begin(uint32_t buildStamp) { stamp_ = buildStamp; }

    // The card thread was restarted (sd_store.cpp watchdog): whatever it was
    // doing is abandoned and the card is mounted again. Counters and a kept
    // sector stay.
    void restart(uint32_t nowMs)
    {
        stats_.state = State::Hung;
        stats_.lastFailure = State::Hung;
        ++stats_.failures;
        phase_ = Phase::Mount;
        retryAtMs_ = nowMs;
    }

    // At most one card operation. `quiet` = sdlog::quietMoment(). Returns
    // whether the card was used (the thread yields when it was not).
    bool step(uint32_t nowMs, bool quiet)
    {
        switch (phase_)
        {
        case Phase::Mount:
            if (static_cast<int32_t>(nowMs - retryAtMs_) < 0)
                return false;
            startUs_ = card_.nowUs();
            ++stats_.mounts;
            if (!card_.mount())
                return fail(card_.error() ? State::NoCard : State::BadFormat, nowMs);
            phase_ = Phase::Finish;
            return true;
        case Phase::Finish:
            if (!finishLast())
                return fail(State::WriteError, nowMs);
            phase_ = Phase::Open;
            return true;
        case Phase::Open:
            return openNext(nowMs);
        case Phase::Write:
            return writeStep(nowMs, quiet);
        }
        return false;
    }

    bool writing() const { return phase_ == Phase::Write; }
    uint32_t currentFile() const { return phase_ == Phase::Write ? writer_.fileNumber() : 0; }
    uint32_t bytesInFile() const { return writer_.bytesInFile(); }
    const Writer &writer() const { return writer_; }

    Stats stats() const
    {
        Stats s = stats_;
        s.file = currentFile();
        s.bytesInFile = s.file ? writer_.bytesInFile() : 0;
        s.sectorsWritten = writer_.sectorsWritten();
        s.everWritten = s.sectorsWritten > 0;
        s.lastWriteMs = writer_.lastWriteMs();
        s.maxWriteUs = writer_.maxWriteUs();
        s.slowWrites = writer_.slowWrites();
        s.stalls = writer_.stalls();
        s.maxCommitUs = writer_.maxCommitUs();
        s.rewritten = writer_.rewritten();
        return s;
    }

private:
    enum class Phase : uint8_t
    {
        Mount,
        Finish,
        Open,
        Write,
    };

    bool fail(State why, uint32_t nowMs)
    {
        stats_.state = why;
        stats_.lastFailure = why;
        stats_.cardError = card_.error();
        ++stats_.failures;
        phase_ = Phase::Mount;
        retryAtMs_ = nowMs + retryMs_;
        retryMs_ = retryMs_ * 2 > RetryMaxMs ? RetryMaxMs : retryMs_ * 2;
        lastFailureMs_ = nowMs;
        return true;
    }

    void healthy(uint32_t nowMs)
    {
        if (nowMs - lastFailureMs_ >= HealthyMs)
            retryMs_ = RetryFirstMs;
    }

    // The highest log file still has its pre-allocated size if the power went
    // (or the card failed) while it was being written. Its sectors are
    // numbered, checked and written in order, so a binary search finds the
    // last one written (about 17 reads) and the file is cut there. A sector
    // that cannot be READ is not the end of the log: then nothing is cut.
    bool finishLast()
    {
        const uint32_t number = card_.highest();
        if (number == 0)
            return true;
        const uint32_t size = card_.fileSectors(number);
        if (size == 0)
            return true;
        if (!card_.read(number, 0, scratch_))
            return false;
        if (!fileHeaderValid(scratch_, number))
            return card_.truncate(number, 0); // created, header never written: holds nothing
        uint32_t whole = 1, end = size; // below `whole` are good; `end` is past the last candidate
        while (whole < end)
        {
            const uint32_t mid = whole + (end - whole) / 2;
            if (!card_.read(number, mid, scratch_))
                return false;
            if (dataSectorValid(scratch_, number, mid))
                whole = mid + 1;
            else
                end = mid;
        }
        return whole >= size || card_.truncate(number, whole);
    }

    // A new file above every other. Rolling: when it does not fit, the oldest
    // logs go first (never the file this boot just filled while another is
    // left), then a smaller file down to SmallestFileBytes, then that one too.
    bool openNext(uint32_t nowMs)
    {
        const uint32_t a = card_.counter(), b = card_.highest();
        const uint32_t number = (a > b ? a : b) + 1;
        card_.setCounter(number);
        uint32_t bytes = FileBytes, first = 0, sectors = 0;
        for (;;)
        {
            const Card::Created made = card_.create(number, bytes, first, sectors);
            if (made == Card::Created::Ok)
                break;
            if (made == Card::Created::Failed)
                return fail(State::WriteError, nowMs);
            uint32_t victim = card_.oldest(number, lastFile_);
            if (!victim && bytes / 2 >= SmallestFileBytes)
            {
                bytes /= 2;
                continue;
            }
            if (!victim)
                victim = card_.oldest(number, 0);
            if (!victim)
                return fail(State::NoSpace, nowMs);
            if (!card_.remove(victim))
                return fail(State::WriteError, nowMs);
            ++stats_.deleted;
            bytes = FileBytes; // room may have opened up for a whole one
        }
        if (sectors < 2)
            return fail(State::NoSpace, nowMs);
        if (bootNumber_ == 0)
            bootNumber_ = number;
        buildFileHeader(scratch_, stamp_, number, bootNumber_, part_);
        if (!card_.write(first, scratch_) || !card_.commit())
            return fail(State::WriteError, nowMs);
        ++part_;
        lastFile_ = number;
        firstSector_ = first;
        writer_.begin(number, sectors);
        phase_ = Phase::Write;
        stats_.state = State::Ready;
        ++stats_.opens;
        stats_.openMs = (card_.nowUs() - startUs_) / 1000;
        stats_.lastCommitMs = nowMs;
        stats_.everCommitted = true;
        notBusySinceMs_ = nowMs;
        return true;
    }

    bool writeStep(uint32_t nowMs, bool quiet)
    {
        // A full file, or one in its last eighth at a quiet moment: commit what
        // is open, then the next file.
        const bool nearlyFull = writer_.index() >= writer_.sectors() - writer_.sectors() / 8;
        if (writer_.full() || (quiet && nearlyFull))
        {
            if (writer_.uncommitted() > 0)
                return commit(nowMs);
            phase_ = Phase::Open;
            startUs_ = card_.nowUs();
            return true;
        }
        if (card_.busy())
        {
            if (nowMs - notBusySinceMs_ >= BusyGiveUpMs)
                return fail(State::Stalled, nowMs);
            return false;
        }
        notBusySinceMs_ = nowMs;
        switch (writer_.next(nowMs, false, source_))
        {
        case Writer::Step::Write:
        {
            const uint32_t index = writer_.index();
            const uint8_t *sector = writer_.sector(source_);
            const uint32_t t = card_.nowUs();
            const bool ok = card_.write(firstSector_ + index, sector);
            writer_.wrote(ok, card_.nowUs() - t, nowMs);
            return ok ? true : fail(State::WriteError, nowMs);
        }
        case Writer::Step::Commit:
            return commit(nowMs);
        case Writer::Step::None:
            break;
        }
        return false;
    }

    bool commit(uint32_t nowMs)
    {
        const uint32_t t = card_.nowUs();
        const bool ok = card_.commit();
        writer_.committed(ok, card_.nowUs() - t, nowMs);
        if (!ok)
            return fail(State::WriteError, nowMs);
        stats_.lastCommitMs = nowMs;
        stats_.everCommitted = true;
        healthy(nowMs);
        return true;
    }

    Card &card_;
    Source &source_;
    Writer writer_;
    Stats stats_;
    Phase phase_ = Phase::Mount;
    uint32_t stamp_ = 0, bootNumber_ = 0, lastFile_ = 0, firstSector_ = 0;
    uint16_t part_ = 0;
    uint32_t retryAtMs_ = 0, retryMs_ = RetryFirstMs, lastFailureMs_ = 0, notBusySinceMs_ = 0, startUs_ = 0;
    alignas(4) uint8_t scratch_[SectorSize] = {};
};
} // namespace sdlog
