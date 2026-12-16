#include "calibration_feedback.h"
// Button-line guard (src/button_guard.h): pulse capture, press qualification,
// the glitch / press / bounce classifier, the CAL hold-and-stopped rule, the
// DBG BTN rate limiter, and what a spike or a real press does to the mode state
// machine in every mode, fed the way main.cpp feeds it.
#include "button_guard.h"
#include "ModeStateMachine.h"
#include <cstdio>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace btnguard;
static int passed = 0, failed = 0;
#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(std::string(#condition) + " line " + std::to_string(__LINE__)); } while (false)
static void test(const std::string &name, const std::function<void()> &body)
{
    try { body(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << " -- " << error.what() << '\n'; }
}

// The four lines, their interrupts and loop(): drive a line LOW/HIGH at a µs
// time (the interrupt runs then), and run the loop's update at a µs time.
struct Sim
{
    Capture capture;
    Guard guard;
    bool level[Lines] = {}; // true = LOW
    uint32_t now = 1000000;
    std::vector<Classified> out;
    Context ctx;

    explicit Sim(uint32_t start = 1000000) : now(start)
    {
        for (int l = 0; l < Lines; ++l)
            capture.seed(l, false, start);
    }
    void edge(int l, bool low, uint32_t at)
    {
        now = at;
        level[l] = low;
        capture.onEdge(l, low, at, ctx);
    }
    // A LOW pulse of `us` starting at `at`, both edges seen by the interrupt.
    void pulse(int l, uint32_t at, uint32_t us)
    {
        edge(l, true, at);
        edge(l, false, at + us);
    }
    void update(uint32_t at)
    {
        now = at;
        Pulse done[Capture::RingSize];
        size_t n = 0;
        while (capture.pop(done[n])) ++n;
        Capture::LineState lines[Lines];
        for (int l = 0; l < Lines; ++l) lines[l] = capture.line(l);
        guard.update(at, lines, level, done, n);
        Classified c;
        while (guard.pop(c)) out.push_back(c);
    }
    // Loop every `stepUs` from now to `until`, true if line l qualified a press on the way.
    bool runTo(uint32_t until, int l = -1, uint32_t stepUs = 100)
    {
        bool pressed = false;
        for (uint32_t t = now + stepUs; static_cast<int32_t>(until - t) >= 0; t += stepUs)
        {
            update(t);
            if (l >= 0 && guard.pressed(l)) pressed = true;
        }
        return pressed;
    }
    int count(Kind k, int l = -1) const
    {
        int n = 0;
        for (const auto &c : out) n += c.kind == k && (l < 0 || c.pulse.line == l);
        return n;
    }
};

static constexpr uint32_t ms(uint32_t v) { return v * 1000u; }

static void capture()
{
    test("a 10 us spike is one pulse with its duration and the context at its start", [] {
        Sim s;
        s.ctx.rpmL = 42;
        s.edge(Cal, true, 2000000);
        s.ctx.rpmL = 0;
        s.edge(Cal, false, 2000010);
        Pulse p;
        CHECK(s.capture.pop(p) && p.line == Cal && p.us() == 10 && p.ctx.rpmL == 42);
        CHECK(!s.capture.pop(p));
    });
    test("a spike shorter than the interrupt latency (handler reads HIGH) is one 0 us pulse", [] {
        Sim s;
        s.capture.onEdge(Lean, false, 2000000, s.ctx); // falling edge, already HIGH again
        s.capture.onEdge(Lean, false, 2000001, s.ctx); // its rising edge
        Pulse p;
        CHECK(s.capture.pop(p) && p.us() == 0 && !s.capture.pop(p));
        s.capture.onEdge(Lean, false, 2000100, s.ctx); // a later spike is a new pulse
        CHECK(s.capture.pop(p) && p.startUs == 2000100);
    });
    test("a full ring drops and counts, never overwrites", [] {
        Sim s;
        for (uint32_t i = 0; i < Capture::RingSize + 5; ++i)
            s.pulse(Disarm, 2000000 + i * 10, 2);
        CHECK(s.capture.lost() == 5);
        Pulse p;
        CHECK(s.capture.pop(p) && p.startUs == 2000000);
    });
}

static void qualification()
{
    test("LEAN/REMOTE/CAL: LOW 19.9 ms is no press; 20 ms is", [] {
        for (int l : {Lean, Remote, Cal})
        {
            Sim s;
            s.edge(l, true, 2000000);
            CHECK(!s.runTo(2000000 + ms(20) - 100, l));
            s.update(2000000 + ms(20));
            CHECK(s.guard.pressed(l) && s.guard.held(l));
            s.update(2000000 + ms(20) + 100);
            CHECK(!s.guard.pressed(l) && s.guard.held(l)); // pressed is one update only
        }
    });
    test("DISARM: LOW 4.9 ms is a glitch; 5 ms is a press", [] {
        Sim s;
        s.pulse(Disarm, 2000000, 4900);
        CHECK(!s.runTo(2300000, Disarm));
        CHECK(s.count(Kind::Glitch, Disarm) == 1 && s.guard.stats(Disarm).glitchMaxUs == 4900);
        s.edge(Disarm, true, 2400000);
        CHECK(s.runTo(2400000 + ms(5), Disarm));
    });
    test("LOW broken by a 50 us HIGH restarts the count: two 15 ms halves are no press", [] {
        Sim s;
        s.pulse(Lean, 2000000, ms(15));
        s.edge(Lean, true, 2000000 + ms(15) + 50);
        CHECK(!s.runTo(2000000 + ms(30), Lean));
        s.edge(Lean, false, 2000000 + ms(30));
        CHECK(!s.runTo(2500000, Lean) && s.guard.stats(Lean).presses == 0 && s.count(Kind::Glitch, Lean) == 2);
    });
    test("pin reads HIGH (rising edge's interrupt not run yet): no press", [] {
        Sim s;
        s.edge(Remote, true, 2000000);
        s.level[Remote] = false; // the pin, not yet the interrupt
        s.update(2000000 + ms(25));
        CHECK(!s.guard.pressed(Remote) && !s.guard.held(Remote));
    });
    test("release needs HIGH for 20 ms: contact chatter while held is not a release", [] {
        Sim s;
        s.edge(Lean, true, 2000000);
        CHECK(s.runTo(2000000 + ms(30), Lean));
        s.edge(Lean, false, 2000000 + ms(100));
        s.edge(Lean, true, 2000000 + ms(105)); // 5 ms open: chatter
        s.runTo(2000000 + ms(200));
        CHECK(s.guard.held(Lean) && s.guard.stats(Lean).presses == 1);
        s.edge(Lean, false, 2000000 + ms(200));
        bool released = false;
        for (uint32_t t = s.now + 100; t <= 2000000 + ms(220); t += 100)
        {
            s.update(t);
            released |= s.guard.released(Lean);
            if (t < 2000000 + ms(220) - 100) CHECK(!released);
        }
        CHECK(released && !s.guard.held(Lean));
    });
    test("a press over before the loop looked (loop stall) still counts, pressed and released", [] {
        Sim s;
        s.pulse(Lean, 2000000, ms(30));
        s.update(2000000 + ms(60));
        CHECK(s.guard.pressed(Lean) && s.guard.released(Lean) && s.count(Kind::Press, Lean) == 1);
    });
    test("qualification survives the micros() wrap", [] {
        Sim s(UINT32_MAX - ms(10));
        s.edge(Remote, true, UINT32_MAX - ms(5));
        CHECK(!s.runTo(UINT32_MAX, Remote));
        CHECK(s.runTo(UINT32_MAX - ms(5) + ms(20), Remote));
    });
    test("a line LOW at power-on is held, not a press; its release is", [] {
        Sim s;
        s.capture.seed(Cal, true, 1000000);
        s.level[Cal] = true;
        s.guard.seedHeld(Cal, 1000000);
        CHECK(!s.runTo(1500000, Cal) && s.guard.held(Cal));
        s.edge(Cal, false, 1600000);
        s.runTo(1700000);
        CHECK(!s.guard.held(Cal) && s.count(Kind::Press, Cal) == 1 && s.guard.stats(Cal).presses == 0);
    });
}

static void classifier()
{
    test("press with bounce on both sides: bounce, press, chatter, bounce; then glitches", [] {
        Sim s;
        const uint32_t t0 = 2000000;
        s.pulse(Lean, t0 - ms(60), 30);     // 60 ms before the press: glitch
        s.pulse(Lean, t0 - ms(2), 200);     // 2 ms before: bounce
        s.pulse(Lean, t0 - 500, 100);       // just before: bounce
        s.edge(Lean, true, t0);             // the press
        s.runTo(t0 + ms(100));
        s.edge(Lean, false, t0 + ms(100));
        s.pulse(Lean, t0 + ms(101), 300);   // chatter on release (still held): bounce
        s.runTo(t0 + ms(140));
        CHECK(!s.guard.held(Lean));
        s.pulse(Lean, t0 + ms(150), 50);    // 49 ms after the release ended: bounce
        s.pulse(Lean, t0 + ms(300), 50);    // long after: glitch
        s.runTo(t0 + ms(500));
        CHECK(s.count(Kind::Press, Lean) == 1 && s.count(Kind::Bounce, Lean) == 4 && s.count(Kind::Glitch, Lean) == 2);
        const LineStats &st = s.guard.stats(Lean);
        CHECK(st.presses == 1 && st.bounces == 4 && st.glitches == 2 && st.glitchMaxUs == 50);
        // The press's own pulse is reported once, with its full duration.
        for (const auto &c : s.out)
            if (c.kind == Kind::Press) CHECK(c.pulse.us() == ms(100) && c.pulse.startUs == t0);
    });
    test("a burst of spikes with no press: every one a glitch, counted per line", [] {
        Sim s;
        for (int i = 0; i < 20; ++i) s.pulse(Cal, 2000000 + i * 1000, 3);
        s.pulse(Remote, 2000500, 7);
        s.runTo(2500000);
        CHECK(s.guard.stats(Cal).glitches == 20 && s.guard.stats(Remote).glitches == 1);
        CHECK(s.guard.stats(Lean).glitches == 0 && s.guard.stats(Disarm).glitches == 0);
        CHECK(s.guard.stats(Cal).presses == 0 && s.guard.stats(Cal).glitchMaxUs == 3);
        CHECK(!s.guard.held(Cal));
    });
    test("one press counts one press, not thousands of samples (the old glL flaw)", [] {
        Sim s;
        s.edge(Cal, true, 2000000);
        s.runTo(2000000 + ms(1500), -1, 10); // 150000 loop samples while LOW
        s.edge(Cal, false, 2000000 + ms(1500));
        s.runTo(2000000 + ms(1700));
        CHECK(s.out.size() == 1 && s.guard.stats(Cal).presses == 1 && s.guard.stats(Cal).glitches == 0);
    });
    test("a full classified queue drops and counts as dropped, still counted by kind", [] {
        Sim s;
        for (uint32_t i = 0; i < 40; ++i) s.pulse(Remote, 2000000 + i * 100, 1);
        for (int i = 0; i < 10; ++i)
        {
            s.now = 2000000 + ms(200) + i;
            Pulse done[Capture::RingSize];
            size_t n = 0;
            while (s.capture.pop(done[n])) ++n;
            Capture::LineState lines[Lines];
            for (int l = 0; l < Lines; ++l) lines[l] = s.capture.line(l);
            s.guard.update(s.now, lines, s.level, done, n); // nobody pops the queue
        }
        CHECK(s.guard.stats(Remote).glitches == 40 && s.guard.stats(Remote).dropped == 40 - Guard::QueueSize);
    });
}

static Motion still()
{
    Motion m;
    m.fresh = true;
    return m;
}

static void cal()
{
    test("CAL result pulses survive millis wrap and a new press clears feedback", [] {
        CalibrationFeedback feedback;
        const uint32_t start = UINT32_MAX - 500;
        for (bool accepted : {true, false})
        {
            feedback.show(start, accepted);
            bool prev = false;
            int pulses = 0;
            for (uint32_t t = 0; t < 5300; ++t)
            {
                CHECK(feedback.displaying(start + t) == (t < (accepted ? 2000u : 5200u)));
                CHECK(feedback.panelFailure(true, false) == (!accepted && t < 5200u));
                CHECK(!feedback.panelFailure(false, false));
                CHECK(!feedback.panelFailure(true, true));
                const bool on = feedback.on(start + t);
                if (!accepted) CHECK(on == (t >= 200 && t < 5200 && (t - 200) % 500 < 250));
                if (on && !prev) ++pulses;
                prev = on;
            }
            CHECK(pulses == (accepted ? 2 : 10));
        }
        feedback.show(0, true);
        feedback.clear();
        CHECK(!feedback.displaying(250) && !feedback.on(250));
    });
    test("stopped: both wheels and both commands under 2 RPM, with fresh status", [] {
        Motion m = still();
        CHECK(stopped(m));
        m.rpmL = 1.9f; m.rpmR = -1.9f;
        CHECK(stopped(m));
        m.rpmR = -2.0f;
        CHECK(!stopped(m));
        m = still(); m.cmdL = 2.5f;
        CHECK(!stopped(m));
        m = still(); m.cmdR = -3.0f;
        CHECK(!stopped(m));
        m = still(); m.fresh = false;
        CHECK(!stopped(m));
    });
    test("CAL starts once on a qualified tap, not again during a reach hold", [] {
        CalHold h;
        CHECK(h.update(true, false, 19, true, still()) == CalHold::Result::None);
        CHECK(h.update(false, true, 0, true, still()) == CalHold::Result::Short);
        CHECK(h.update(true, false, 20, true, still()) == CalHold::Result::Start);
        CHECK(h.update(true, false, 1500, true, still()) == CalHold::Result::None);
        CHECK(h.update(true, false, 5000, true, still()) == CalHold::Result::None);
        CHECK(h.update(false, true, 0, true, still()) == CalHold::Result::None); // released after the start: not short
        CHECK(h.update(true, false, 20, true, still()) == CalHold::Result::Start); // next press
    });
    test("CAL tapped while moving or commanded to move: moving, and that press is spent", [] {
        CalHold h;
        Motion m = still();
        m.rpmL = 12;
        CHECK(h.update(true, false, 20, true, m) == CalHold::Result::Moving);
        CHECK(h.update(true, false, 3000, true, still()) == CalHold::Result::None); // stopping later doesn't start it
        CHECK(h.update(false, true, 0, true, still()) == CalHold::Result::None);
        m = still();
        m.cmdR = 40; // leaning while holding CAL
        CHECK(h.update(true, false, 20, true, m) == CalHold::Result::Moving);
        h.update(false, true, 0, true, still());
        m = still();
        m.fresh = false; // no VESC status to prove the chair is stopped
        CHECK(h.update(true, false, 20, true, m) == CalHold::Result::Stale);
    });
    test("CAL switch tap: reject a 19 ms glitch, accept a 60 ms tap exactly once", [] {
        Sim s;
        CalHold h;
        int starts = 0;
        for (uint32_t t = 0; t <= 300; ++t)
        {
            const uint32_t now = 2000000 + ms(t);
            if (t == 0 || t == 150) s.edge(Cal, true, now);
            if (t == 19 || t == 210) s.edge(Cal, false, now);
            s.update(now);
            const auto &line = s.capture.line(Cal);
            const uint32_t lowMs = line.low ? (now - line.startUs) / 1000 : 0;
            if (h.update(s.guard.held(Cal), s.guard.released(Cal), lowMs, true, still()) == CalHold::Result::Start)
            {
                CHECK(t == 170);
                ++starts;
            }
        }
        CHECK(starts == 1);
    });
    test("CAL outside LEAN does nothing and logs nothing", [] {
        CalHold h;
        CHECK(h.update(true, false, 1000, false, still()) == CalHold::Result::None);
        CHECK(h.update(false, true, 0, false, still()) == CalHold::Result::None);
        CHECK(h.update(true, false, 200, false, still()) == CalHold::Result::None);
        CHECK(h.update(false, true, 0, false, still()) == CalHold::Result::None);
    });
    test("CAL held at power-on never starts a calibration", [] {
        CalHold h;
        h.seedHeld();
        CHECK(h.update(true, false, 60000, true, still()) == CalHold::Result::None);
        CHECK(h.update(false, true, 0, true, still()) == CalHold::Result::None);
        CHECK(h.update(true, false, 1000, true, still()) == CalHold::Result::Start);
    });
    test("CAL glitches never reach the CAL rule: a 10 us spike is no held press", [] {
        Sim s;
        CalHold h;
        s.pulse(Cal, 2000000, 10);
        for (uint32_t t = 2000000; t < 2000000 + ms(2000); t += 500)
        {
            s.update(t);
            const auto &line = s.capture.line(Cal);
            const uint32_t lowMs = s.guard.held(Cal) && line.low && s.level[Cal] ? (t - line.startUs) / 1000 : 0;
            CHECK(h.update(s.guard.held(Cal), s.guard.released(Cal), lowMs, true, still()) == CalHold::Result::None);
        }
    });
    test("reach hold constant stays well past the start", [] {
        CHECK(common::CAL_REACH_HOLD_MS >= common::CAL_HOLD_MS + 3000);
        CHECK(common::CAL_REACH_HOLD_MS == 4000 && common::CAL_HOLD_MS == 20 && common::BUTTON_QUALIFY_MS == 20 && common::DISARM_QUALIFY_MS == 5);
    });
}

static void rateLimit()
{
    test("rate limiter: a burst of 20, then one per 50 ms", [] {
        RateLimiter r(20, 20);
        int ok = 0;
        for (int i = 0; i < 100; ++i) ok += r.allow(1000);
        CHECK(ok == 20);
        CHECK(!r.allow(1049) && r.allow(1050) && !r.allow(1050));
        ok = 0;
        for (uint32_t t = 1051; t <= 11050; ++t) ok += r.allow(t); // 10 s of a line every ms
        CHECK(ok == 200);
    });
    test("rate limiter: long quiet refills only to the burst; survives the millis() wrap", [] {
        RateLimiter r(20, 20);
        r.allow(UINT32_MAX - 10);
        int ok = 0;
        for (int i = 0; i < 100; ++i) ok += r.allow(UINT32_MAX - 10 + 3600000u); // an hour later, past the wrap
        CHECK(ok == 20);
    });
}

// The mode state machine, fed the way main.cpp feeds it: edge = pressed = the
// guard's qualified press. Before 2026-12-01 edge was the raw FALLING interrupt.
struct Chair
{
    Sim s;
    ModeStateMachine m;
    bool seated = true;
    uint32_t t = 0;
    common::mode current() const { return m.current(); }
    void loopTo(uint32_t untilUs)
    {
        for (uint32_t at = s.now + 500; static_cast<int32_t>(untilUs - at) >= 0; at += 500)
        {
            s.update(at);
            ModeStateMachine::Inputs in;
            const auto b = [this](int l) {
                ModeStateMachine::Button x;
                x.edge = x.pressed = s.guard.pressed(l);
                x.released = s.guard.released(l);
                return x;
            };
            in.lean = b(Lean);
            in.remote = b(Remote);
            in.disarm = b(Disarm);
            in.leanHeld = s.level[Lean];
            in.seated = seated;
            m.update(in, at / 1000);
            m.applySeat(seated, at / 1000);
        }
    }
    // A real press: LOW for `holdMs` with the loop running through it, then 100 ms released.
    void press(int line, uint32_t holdMs)
    {
        s.edge(line, true, s.now + 1000);
        loopTo(s.now + ms(holdMs));
        s.edge(line, false, s.now);
        loopTo(s.now + ms(100));
    }
    void enter(common::mode target)
    {
        m.begin(common::DISARM);
        if (target == common::DISARM) return;
        const int line = target == common::LEAN ? Lean : target == common::REMOTE ? Remote : Disarm;
        const uint32_t hold = target == common::ASSIST ? ms(700) : ms(60);
        s.edge(line, true, s.now + 1000);
        loopTo(s.now + hold);
        s.edge(line, false, s.now);
        loopTo(s.now + ms(200));
        CHECK(current() == target);
    }
};

static void modes()
{
    const common::mode all[] = {common::DISARM, common::LEAN, common::REMOTE, common::ASSIST};
    test("a 10 us spike on any line changes no mode, seated or not, in any mode", [&all] {
        for (common::mode start : all)
            for (int line : {Lean, Remote, Disarm, Cal})
                for (bool seated : {true, false})
                {
                    Chair c;
                    c.enter(start);
                    c.seated = seated;
                    c.loopTo(c.s.now + ms(50)); // an empty seat drops LEAN/ASSIST to DISARM on its own
                    const common::mode before = c.current(), selected = c.m.selected();
                    c.s.pulse(line, c.s.now + 1000, 10);
                    c.loopTo(c.s.now + ms(1000));
                    CHECK(c.current() == before && c.m.selected() == selected);
                }
    });
    test("a burst of 100 spikes 1 ms apart changes no mode either", [&all] {
        for (common::mode start : all)
            for (int line : {Lean, Remote, Disarm})
            {
                Chair c;
                c.enter(start);
                for (int i = 0; i < 100; ++i) c.s.pulse(line, c.s.now + 1000, 50);
                c.loopTo(c.s.now + ms(1000));
                CHECK(c.current() == start);
            }
    });
    test("real presses: REMOTE 30 ms, LEAN 30 ms, DISARM 6 ms, DISARM held 600 ms -> ASSIST", [] {
        Chair c;
        c.enter(common::DISARM);
        c.press(Remote, 30);
        CHECK(c.current() == common::REMOTE);
        c.press(Lean, 30);
        CHECK(c.current() == common::LEAN);
        c.press(Disarm, 6);
        CHECK(c.current() == common::DISARM);
        c.loopTo(c.s.now + ms(300));
        c.press(Disarm, 600);
        CHECK(c.current() == common::ASSIST);
    });
    test("DISARM's ASSIST hold ends on a real release, not on 5 ms of chatter", [] {
        Chair c;
        c.enter(common::LEAN);
        c.s.edge(Disarm, true, c.s.now + 1000);
        c.loopTo(c.s.now + ms(200));
        CHECK(c.current() == common::DISARM);
        c.s.edge(Disarm, false, c.s.now);
        c.s.edge(Disarm, true, c.s.now + ms(5));
        c.loopTo(c.s.now + ms(500));
        CHECK(c.current() == common::ASSIST);
        c.s.edge(Disarm, false, c.s.now);
        c.loopTo(c.s.now + ms(100));
        c.s.pulse(Disarm, c.s.now + 1000, ms(10));
        c.loopTo(c.s.now + ms(100));
        CHECK(c.current() == common::DISARM);
    });
    test("LEAN 19 ms (too short) leaves DISARM; with the seat empty LEAN never engages", [] {
        Chair c;
        c.enter(common::DISARM);
        c.s.pulse(Lean, c.s.now + 1000, ms(19));
        c.loopTo(c.s.now + ms(300));
        CHECK(c.current() == common::DISARM);
        c.seated = false;
        c.s.pulse(Lean, c.s.now + 1000, ms(60));
        c.loopTo(c.s.now + ms(300));
        CHECK(c.current() == common::DISARM);
    });
}

int main()
{
    capture();
    qualification();
    classifier();
    cal();
    rateLimit();
    modes();
    std::cout << "TOTAL " << passed + failed << " / PASS " << passed << " / FAIL " << failed << '\n';
    return failed ? 1 : 0;
}
