#pragma once

// Button-line guard (2026-12-01). After a rewire the wheels-off bench test
// aborted three times on "button" with nobody near the chair, and the glitch
// telemetry caught a raw LOW on the CAL line while the motors ran. Before this,
// the FALLING-edge interrupts latched "pending" mode presses and ezButton's
// 50 ms loop-sampled debounce confirmed them; a CAL press needed only the 50 ms.
//
// Now:
//  - Capture: each of the four lines has a CHANGE interrupt that calls onEdge()
//    with micros() and the level it read. It keeps the line's open pulse and
//    queues every finished LOW pulse (start/end µs, plus what the chair was doing
//    when it started) in a ring buffer. No printing, no decisions.
//  - Guard (loop): a press qualifies only once the line has been LOW without a
//    break for its qualification time (drive_constants.h); a release needs the
//    line HIGH for BUTTON_RELEASE_MS. Every finished pulse is classified as a
//    press (the pulse that qualified), bounce (within BUTTON_BOUNCE_MS of a
//    press, or inside one) or glitch (anything else), counted per line and
//    queued for one DBG BTN line.
//  - CalHold: the CAL rule (held CAL_HOLD_MS, chair stopped).
//  - RateLimiter: token bucket for the DBG BTN lines.
//
// Pure logic, no Arduino: main.cpp wires the pins, interrupts and logging.
// Tests: tests/native/button_guard_test.cpp. All times are unsigned and compared
// by difference, so micros() (wraps every 71.6 min) and millis() wraps are fine.

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "drive_constants.h"

namespace btnguard
{
enum Line : uint8_t
{
    Lean = 0,
    Remote = 1,
    Disarm = 2,
    Cal = 3
};
constexpr int Lines = 4;

inline const char *lineName(int line)
{
    static const char *const names[Lines] = {"lean", "remote", "disarm", "cal"};
    return line >= 0 && line < Lines ? names[line] : "?";
}

// LOW this long without a break is a press. CAL's own press is the 20 ms one;
// starting a calibration needs CAL_HOLD_MS on top (CalHold).
constexpr uint32_t qualifyUs(int line)
{
    return (line == Disarm ? common::DISARM_QUALIFY_MS : common::BUTTON_QUALIFY_MS) * 1000u;
}
constexpr uint32_t ReleaseUs = common::BUTTON_RELEASE_MS * 1000u;
constexpr uint32_t BounceUs = common::BUTTON_BOUNCE_MS * 1000u;

// What the chair was doing when a pulse started: the latest VESC status the
// firmware has. main.cpp refreshes it every loop; the interrupt copies it.
struct Context
{
    uint8_t mode = 0;      // common::mode
    float imL = 0, imR = 0;   // motor current, A
    float iinL = 0, iinR = 0; // input (battery) current, A
    float rpmL = 0, rpmR = 0; // measured wheel RPM
    float vin = 0;            // battery voltage
};

struct Pulse
{
    uint32_t startUs = 0, endUs = 0;
    uint8_t line = 0;
    Context ctx;
    uint32_t us() const { return endUs - startUs; }
};

// Interrupt side. main.cpp calls onEdge from the CHANGE interrupts and reads
// line()/pop() with interrupts off.
class Capture
{
public:
    static constexpr size_t RingSize = 64;
    // Two interrupt calls this close, both reading HIGH, are one sub-latency spike.
    static constexpr uint32_t SpikeMergeUs = 3;

    struct LineState
    {
        bool low = false;   // a pulse is open
        bool spike = false; // the last pulse was a 0 µs spike
        uint32_t startUs = 0, endUs = 0; // the open pulse's start; the last pulse's end
        Context ctx;        // at the open pulse's start
    };

    // The level at boot, so a button held at power-on isn't taken for an edge.
    void seed(int line, bool low, uint32_t us)
    {
        LineState &s = lines_[line];
        s = LineState{};
        s.low = low;
        s.startUs = s.endUs = us;
    }

    // From the line's CHANGE interrupt: the time and the level read right then.
    // A pulse shorter than the interrupt latency is over before the handler reads
    // the pin: it reads HIGH with no pulse open. That is queued as a 0 µs pulse,
    // once (both of its edges may each call this).
    void onEdge(int line, bool low, uint32_t us, const Context &now)
    {
        LineState &s = lines_[line];
        if (low)
        {
            if (!s.low)
            {
                s.low = true;
                s.spike = false;
                s.startUs = us;
                s.ctx = now;
            }
            return;
        }
        if (s.low)
        {
            s.low = false;
            s.endUs = us;
            push(line, s.startUs, us, s.ctx);
            return;
        }
        if (s.spike && us - s.endUs < SpikeMergeUs)
            return;
        s.spike = true;
        s.endUs = us;
        push(line, us, us, now);
    }

    bool pop(Pulse &p)
    {
        if (!count_)
            return false;
        p = ring_[head_];
        head_ = (head_ + 1) % RingSize;
        --count_;
        return true;
    }
    const LineState &line(int l) const { return lines_[l]; }
    uint32_t lost() const { return lost_; } // pulses dropped because the ring was full

private:
    void push(int line, uint32_t start, uint32_t end, const Context &ctx)
    {
        if (count_ == RingSize)
        {
            ++lost_;
            return;
        }
        Pulse &p = ring_[(head_ + count_) % RingSize];
        p.startUs = start;
        p.endUs = end;
        p.line = static_cast<uint8_t>(line);
        p.ctx = ctx;
        ++count_;
    }

    LineState lines_[Lines];
    Pulse ring_[RingSize];
    size_t head_ = 0, count_ = 0;
    uint32_t lost_ = 0;
};

enum class Kind : uint8_t
{
    Glitch,
    Press,
    Bounce
};
inline char kindLetter(Kind k) { return k == Kind::Press ? 'p' : k == Kind::Bounce ? 'b' : 'g'; }

struct Classified
{
    Pulse pulse;
    Kind kind = Kind::Glitch;
};

// Per line, since boot (DBG IO).
struct LineStats
{
    uint32_t glitches = 0, presses = 0, bounces = 0;
    uint32_t dropped = 0;     // classified pulses with no DBG BTN line (rate limit, full link or queue)
    uint32_t glitchMaxUs = 0; // longest glitch
};

// Loop side: qualifies presses and releases from the interrupt timestamps and
// classifies every finished pulse.
class Guard
{
public:
    static constexpr size_t PendingMax = 8; // per line: short pulses that may yet be pre-press bounce
    static constexpr size_t QueueSize = 32; // classified pulses waiting for a DBG BTN line
    static constexpr uint32_t ForgetReleaseUs = 1000000;

    // A line LOW at boot (Capture::seed) counts as already held: no press event,
    // as ezButton did (it took its first reading as the steady state). Its pulse
    // is reported as the press when it ends.
    void seedHeld(int line, uint32_t startUs)
    {
        held_[line] = true;
        qualStartUs_[line] = startUs;
        qualStartValid_[line] = true;
    }

    // Once per loop. lines: Capture's line states and rawLow: digital reads, both
    // taken with interrupts off; nowUs: micros() taken after them. done: the
    // finished pulses popped from Capture, oldest first.
    void update(uint32_t nowUs, const Capture::LineState lines[Lines], const bool rawLow[Lines], const Pulse *done,
                size_t count)
    {
        for (int l = 0; l < Lines; ++l)
            pressed_[l] = released_[l] = false;
        for (size_t i = 0; i < count; ++i)
            finished(done[i]);
        for (int l = 0; l < Lines; ++l)
        {
            const Capture::LineState &s = lines[l];
            // Qualify: LOW without a break (the interrupt saw no HIGH since startUs,
            // and the pin still reads LOW) for the qualification time.
            if (!held_[l] && s.low && rawLow[l] && nowUs - s.startUs >= qualifyUs(l))
                press(l, s.startUs);
            // Release: HIGH (both views) for ReleaseUs since the last pulse ended.
            if (held_[l] && !s.low && !rawLow[l] && nowUs - s.endUs >= ReleaseUs)
            {
                held_[l] = false;
                released_[l] = true;
                releaseEndUs_[l] = s.endUs;
                releaseValid_[l] = true;
            }
            // Long after a release, forget it (only so a micros() wrap can't match it).
            if (releaseValid_[l] && !held_[l] && nowUs - releaseEndUs_[l] > ForgetReleaseUs)
                releaseValid_[l] = false;
            // A pending short pulse that no press followed within the bounce window is a glitch.
            Pending &p = pending_[l];
            while (p.count && nowUs - p.items[p.head].endUs >= BounceUs + qualifyUs(l))
                emit(takePending(l), Kind::Glitch);
        }
    }

    bool pressed(int l) const { return pressed_[l]; }   // qualified this update
    bool released(int l) const { return released_[l]; } // released this update
    bool held(int l) const { return held_[l]; }
    // Start (µs) of the pulse that qualified the current or last press.
    uint32_t pressStartUs(int l) const { return qualStartUs_[l]; }

    bool pop(Classified &c)
    {
        if (!queued_)
            return false;
        c = queue_[queueHead_];
        queueHead_ = (queueHead_ + 1) % QueueSize;
        --queued_;
        return true;
    }
    void noteDropped(int l) { ++stats_[l].dropped; }
    const LineStats &stats(int l) const { return stats_[l]; }

private:
    struct Pending
    {
        Pulse items[PendingMax];
        size_t head = 0, count = 0;
    };

    void press(int l, uint32_t startUs)
    {
        held_[l] = true;
        pressed_[l] = true;
        qualStartUs_[l] = startUs;
        qualStartValid_[l] = true;
        ++stats_[l].presses;
        // Short pulses just before it were its contact bounce.
        Pending &p = pending_[l];
        while (p.count)
        {
            const Pulse &oldest = p.items[p.head];
            const uint32_t gap = startUs - oldest.endUs;
            emit(takePending(l), gap <= BounceUs ? Kind::Bounce : Kind::Glitch);
        }
    }

    void finished(const Pulse &pulse)
    {
        const int l = pulse.line;
        if (l < 0 || l >= Lines)
            return;
        if (qualStartValid_[l] && pulse.startUs == qualStartUs_[l])
        {
            qualStartValid_[l] = false; // the qualifying pulse ended
            emit(pulse, Kind::Press);
            return;
        }
        if (!held_[l] && pulse.us() >= qualifyUs(l))
        {
            // Long enough, but over before the loop looked (a loop stall): still a press.
            press(l, pulse.startUs);
            qualStartValid_[l] = false;
            emit(pulse, Kind::Press);
            return;
        }
        if (held_[l] || (releaseValid_[l] && pulse.startUs - releaseEndUs_[l] <= BounceUs))
        {
            emit(pulse, Kind::Bounce); // chatter while held, or bounce after the release
            return;
        }
        Pending &p = pending_[l];
        if (p.count == PendingMax)
            emit(takePending(l), Kind::Glitch);
        p.items[(p.head + p.count) % PendingMax] = pulse;
        ++p.count;
    }

    Pulse takePending(int l)
    {
        Pending &p = pending_[l];
        const Pulse pulse = p.items[p.head];
        p.head = (p.head + 1) % PendingMax;
        --p.count;
        return pulse;
    }

    void emit(const Pulse &pulse, Kind kind)
    {
        LineStats &s = stats_[pulse.line];
        if (kind == Kind::Glitch)
        {
            ++s.glitches;
            if (pulse.us() > s.glitchMaxUs)
                s.glitchMaxUs = pulse.us();
        }
        else if (kind == Kind::Bounce)
            ++s.bounces;
        if (queued_ == QueueSize)
        {
            ++s.dropped;
            return;
        }
        Classified &c = queue_[(queueHead_ + queued_) % QueueSize];
        c.pulse = pulse;
        c.kind = kind;
        ++queued_;
    }

    bool held_[Lines] = {}, pressed_[Lines] = {}, released_[Lines] = {};
    uint32_t qualStartUs_[Lines] = {};
    bool qualStartValid_[Lines] = {}; // the qualifying pulse hasn't finished yet
    uint32_t releaseEndUs_[Lines] = {};
    bool releaseValid_[Lines] = {};
    Pending pending_[Lines];
    LineStats stats_[Lines];
    Classified queue_[QueueSize];
    size_t queueHead_ = 0, queued_ = 0;
};

// What the chair is doing, for the CAL stopped-check.
struct Motion
{
    bool fresh = false;           // both VESCs' STATUS_1 under CAL_STATUS_FRESH_MS old
    float rpmL = 0, rpmR = 0;     // measured
    float cmdL = 0, cmdR = 0;     // largest of the target and the sent RPM, per side
};

inline bool stopped(const Motion &m)
{
    const float still = common::CAL_STILL_RPM;
    return m.fresh && fabsf(m.rpmL) < still && fabsf(m.rpmR) < still && fabsf(m.cmdL) < still &&
           fabsf(m.cmdR) < still;
}

// CAL rule: one decision per press. Start when the raw line has been LOW without
// a break for CAL_HOLD_MS and the chair is stopped; a press released before that
// is "short". Only while armed (LEAN selected): elsewhere CAL does nothing.
class CalHold
{
public:
    enum class Result : uint8_t
    {
        None,
        Start,   // start a calibration now
        Short,   // released before CAL_HOLD_MS
        Moving,  // held long enough, but a wheel turns or motion is commanded
        Stale    // held long enough, but no fresh VESC status to prove the chair is stopped
    };

    // CAL LOW at power-on: that hold never starts a calibration (a shorted line
    // would otherwise start one, then hold it open forever). Release and press again.
    void seedHeld() { decided_ = true; }

    // held/released: the CAL line's qualified state (Guard). lowMs: how long the
    // raw line has been LOW without a break (0 when HIGH).
    Result update(bool held, bool released, uint32_t lowMs, bool armed, const Motion &m)
    {
        if (released)
        {
            const bool wasShort = !decided_ && armed;
            decided_ = false;
            return wasShort ? Result::Short : Result::None;
        }
        if (!held || decided_ || lowMs < common::CAL_HOLD_MS)
            return Result::None;
        decided_ = true;
        if (!armed)
            return Result::None;
        if (!m.fresh)
            return Result::Stale;
        return stopped(m) ? Result::Start : Result::Moving;
    }

private:
    bool decided_ = false;
};

inline const char *resultName(CalHold::Result r)
{
    switch (r)
    {
    case CalHold::Result::Start: return "start";
    case CalHold::Result::Short: return "short";
    case CalHold::Result::Moving: return "moving";
    case CalHold::Result::Stale: return "stale";
    default: return "none";
    }
}

// Token bucket: `perSecond` lines a second on average, bursts up to `burst`.
class RateLimiter
{
public:
    RateLimiter(uint32_t perSecond, uint32_t burst)
        : perSecond_(perSecond), capacity_(burst * 1000u), tokens_(burst * 1000u) {}

    bool allow(uint32_t nowMs)
    {
        if (started_)
        {
            const uint64_t refill = static_cast<uint64_t>(nowMs - lastMs_) * perSecond_; // milli-tokens
            tokens_ = static_cast<uint32_t>(tokens_ + refill > capacity_ ? capacity_ : tokens_ + refill);
        }
        started_ = true;
        lastMs_ = nowMs;
        if (tokens_ < 1000u)
            return false;
        tokens_ -= 1000u;
        return true;
    }

private:
    uint32_t perSecond_, capacity_, tokens_;
    uint32_t lastMs_ = 0;
    bool started_ = false;
};
} // namespace btnguard
